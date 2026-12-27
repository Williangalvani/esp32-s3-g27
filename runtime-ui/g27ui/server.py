"""aiohttp server: static UI, REST API and the 30 Hz WebSocket stream."""
from __future__ import annotations

import argparse
import asyncio
import json
import logging
import os
import time

from aiohttp import WSMsgType, web

from . import ffpackets as fp, udev
from .forces import ForceError
from .service import ActionError, WheelService

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STATIC = os.path.join(ROOT, "static")
log = logging.getLogger("g27ui")

SERVICE = web.AppKey("service", WheelService)
CLIENTS = web.AppKey("clients", set)


def _json(data, status: int = 200) -> web.Response:
    return web.json_response(data, status=status, dumps=lambda o: json.dumps(o, default=str))


def _err(message: str, status: int = 409, hint: str | None = None) -> web.Response:
    body = {"ok": False, "error": message}
    if hint == "udev":
        body["udev_rules"] = udev.all_rules()
    return _json(body, status)


async def _body(request: web.Request) -> dict:
    if not request.can_read_body:
        return {}
    try:
        data = await request.json()
    except (json.JSONDecodeError, ValueError):
        raise web.HTTPBadRequest(text=json.dumps({"ok": False, "error": "JSON inválido"}),
                                 content_type="application/json")
    return data if isinstance(data, dict) else {}


def action(fn):
    async def handler(request: web.Request):
        svc: WheelService = request.app[SERVICE]
        try:
            body = await _body(request)
            return _json(await fn(svc, body, request))
        except (ActionError, ForceError) as exc:
            return _err(str(exc), getattr(exc, "status", 409), getattr(exc, "hint", None))
        except (KeyError, TypeError, ValueError) as exc:
            return _err(f"parâmetro inválido: {exc}", 400)
        except OSError as exc:
            return _err(f"erro de I/O: {exc}", 500)
    return handler


# ----------------------------------------------------------------- GET
async def index(request):
    return web.FileResponse(os.path.join(STATIC, "index.html"),
                            headers={"Cache-Control": "no-cache"})


async def api_status(request):
    return _json(request.app[SERVICE].status())


async def api_state(request):
    svc = request.app[SERVICE]
    return _json({"live": svc.live(), "shifter": svc.telemetry.shifter,
                  "ffb": svc.forces.status()["active"]})


async def api_devices(request):
    return _json(request.app[SERVICE].devices())


async def api_telemetry(request):
    return _json(request.app[SERVICE].telemetry.snapshot())


async def api_uart_log(request):
    svc = request.app[SERVICE]
    n = max(1, min(int(request.query.get("n", 300)), 2000))
    flt = request.query.get("filter", "").lower()
    since = int(request.query.get("since", 0))
    lines = [l for l in svc.telemetry.lines if l["seq"] > since and (not flt or flt in l["line"].lower())]
    return _json({"uart": svc.uart_info(), "lines": lines[-n:]})


async def api_udev(request):
    return web.Response(text=udev.all_rules(), content_type="text/plain")


async def api_config(request):
    svc = request.app[SERVICE]
    return _json({"config": svc.config, "capabilities": svc.capabilities(), "sysfs": svc.sysfs,
                  "ffb": svc.forces.status()})


# ----------------------------------------------------------------- POST
@action
async def post_range(svc, b, r):
    return svc.set_range(int(b["degrees"]))


@action
async def post_combine(svc, b, r):
    return svc.set_combine_pedals(bool(b["enabled"]))


@action
async def post_leds(svc, b, r):
    return svc.set_leds(int(b["mask"]))


@action
async def post_led_sweep(svc, b, r):
    return svc.led_sweep(float(b.get("step_s", 0.12)), int(b.get("cycles", 2)))


@action
async def post_autocenter(svc, b, r):
    return svc.forces.set_autocenter(float(b["strength"]))


@action
async def post_gain(svc, b, r):
    return svc.forces.set_gain(float(b["gain"]))


@action
async def post_constant(svc, b, r):
    return svc.forces.constant(float(b["level"]) / 100.0, b.get("duration_s"))


@action
async def post_effect(svc, b, r):
    return svc.forces.effect(str(b["type"]), float(b.get("strength", 25)) / 100.0,
                             b.get("duration_s"), int(b.get("period_ms", 200)),
                             int(b.get("deadband", 2)), bool(b.get("hires", True)))


@action
async def post_stop(svc, b, r):
    return svc.forces.stop_all(b.get("reason", "user"))


@action
async def post_raw(svc, b, r):
    pkt = fp.parse_hex(str(b["hex"]))
    return svc.forces.raw(pkt, bool(b.get("allow_unsafe", False)), b.get("duration_s"))


@action
async def post_mapping(svc, b, r):
    return svc.set_mapping(b.get("axes"), b.get("invert"))


@action
async def post_reset_esp32(svc, b, r):
    """The ONLY way to reset the board. Requires a JSON body {"confirm": true}
    sent as application/json: an accidental bare POST does nothing, and a
    cross-origin page cannot send it without a CORS preflight (which we never
    approve)."""
    if r.content_type != "application/json" or b.get("confirm") is not True:
        raise ActionError('envie {"confirm": true} como application/json para resetar o ESP32',
                          status=400)
    return await svc.reset_esp32()


# ----------------------------------------------------------------- WS
async def ws_handler(request):
    svc: WheelService = request.app[SERVICE]
    ws = web.WebSocketResponse(heartbeat=5.0)
    await ws.prepare(request)
    request.app[CLIENTS].add(ws)
    sender = asyncio.create_task(_ws_sender(svc, ws))
    try:
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            try:
                data = json.loads(msg.data)
            except ValueError:
                continue
            if data.get("cmd") == "stop":
                res = svc.forces.stop_all("ws")
                await ws.send_json({"type": "ack", "cmd": "stop", "result": res})
    finally:
        sender.cancel()
        request.app[CLIENTS].discard(ws)
        # Safety: a client going away stops every force.
        if svc.forces.active:
            log.info("client disconnected with active forces -> stop all")
            svc.forces.stop_all("client_disconnect")
    return ws


async def _ws_sender(svc: WheelService, ws: web.WebSocketResponse):
    last_seq = max(0, svc.telemetry.seq - 200)
    frame = 0
    try:
        while not ws.closed:
            t0 = time.monotonic()
            msg = {"type": "state", "live": svc.live(), "ffb": svc.forces.status(),
                   "uart": svc.uart_info(), "esp_reset": svc.reset_status()}
            lines = svc.telemetry.lines_since(last_seq)
            if lines:
                last_seq = lines[-1]["seq"]
                msg["log"] = lines[-300:]
            if frame % 10 == 0:
                msg["telemetry"] = svc.telemetry.snapshot()
                msg["sysfs"] = svc.sysfs
                msg["capabilities"] = svc.capabilities()
            if frame % 60 == 0:
                msg["devices"] = svc.devices()
            await ws.send_str(json.dumps(msg, default=str))
            frame += 1
            await asyncio.sleep(max(0.0, 1 / 30 - (time.monotonic() - t0)))
    except (ConnectionResetError, asyncio.CancelledError, RuntimeError):
        pass


# ----------------------------------------------------------------- app
def make_app(service: WheelService) -> web.Application:
    app = web.Application()
    app[SERVICE] = service
    app[CLIENTS] = set()

    async def on_startup(app):
        await service.start()

    async def on_shutdown(app):
        for ws in list(app[CLIENTS]):
            await ws.close()
        await service.stop()

    app.on_startup.append(on_startup)
    app.on_shutdown.append(on_shutdown)
    app.router.add_get("/", index)
    app.router.add_get("/api/status", api_status)
    app.router.add_get("/api/state", api_state)
    app.router.add_get("/api/devices", api_devices)
    app.router.add_get("/api/telemetry", api_telemetry)
    app.router.add_get("/api/uart/log", api_uart_log)
    app.router.add_get("/api/udev", api_udev)
    app.router.add_get("/api/config", api_config)
    app.router.add_post("/api/range", post_range)
    app.router.add_post("/api/combine_pedals", post_combine)
    app.router.add_post("/api/leds", post_leds)
    app.router.add_post("/api/leds/sweep", post_led_sweep)
    app.router.add_post("/api/autocenter", post_autocenter)
    app.router.add_post("/api/gain", post_gain)
    app.router.add_post("/api/ffb/constant", post_constant)
    app.router.add_post("/api/ffb/effect", post_effect)
    app.router.add_post("/api/ffb/stop", post_stop)
    app.router.add_post("/api/ffb/raw", post_raw)
    app.router.add_post("/api/config/mapping", post_mapping)
    app.router.add_post("/api/reset-esp32", post_reset_esp32)
    app.router.add_get("/ws", ws_handler)
    app.router.add_static("/static/", STATIC, show_index=False)
    return app


def main(argv=None):
    ap = argparse.ArgumentParser(description="G27-ESP32S3 runtime UI")
    ap.add_argument("--host", default=os.environ.get("G27_HOST", "127.0.0.1"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("G27_PORT", 8727)))
    ap.add_argument("--uart", default=os.environ.get("G27_UART"),
                    help="force a UART path (default: auto, /dev/serial/by-id/*1a86*)")
    ap.add_argument("--no-uart", action="store_true", help="do not open the UART at all")
    ap.add_argument("--config", default=os.environ.get("G27_CONFIG", os.path.join(ROOT, "config.json")))
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    service = WheelService(args.config, uart_override=args.uart, uart_enabled=not args.no_uart)
    app = make_app(service)
    print(f"G27 runtime UI on http://{args.host}:{args.port}", flush=True)
    web.run_app(app, host=args.host, port=args.port, print=None,
                handle_signals=True, shutdown_timeout=3)


if __name__ == "__main__":
    main()
