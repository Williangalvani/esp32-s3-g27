#!/usr/bin/env python3
"""Smoke test against a RUNNING server (default http://127.0.0.1:8727).

Read-only: only GET requests and one WebSocket frame. Never sends forces,
never touches the serial port itself.

    python3 tests/smoke.py [--url http://127.0.0.1:8727] [--require-device]
"""
import argparse
import asyncio
import json
import sys
import urllib.request


def get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return r.status, r.read()


async def ws_frame(url):
    import aiohttp
    async with aiohttp.ClientSession() as s:
        async with s.ws_connect(url.replace("http", "ws", 1) + "/ws") as ws:
            return await ws.receive_json(timeout=5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8727")
    ap.add_argument("--require-device", action="store_true",
                    help="fail if the G27 / UART telemetry is not live")
    args = ap.parse_args()
    ok = True

    def check(cond, msg):
        nonlocal ok
        print(("PASS " if cond else "FAIL ") + msg)
        ok &= bool(cond)

    st, body = get(args.url + "/")
    check(st == 200 and b"G27 Runtime" in body, f"GET / -> {st}")
    for path in ("/static/app.js", "/static/style.css", "/api/devices", "/api/telemetry",
                 "/api/uart/log?n=5", "/api/udev", "/api/config", "/api/state"):
        st, _ = get(args.url + path)
        check(st == 200, f"GET {path} -> {st}")

    st, body = get(args.url + "/api/status")
    data = json.loads(body)
    check(st == 200, f"GET /api/status -> {st}")
    live, tel, sysfs = data["live"], data["telemetry"], data["sysfs"]
    steer = live["steering"]
    print(f"     connected={live['connected']} steering raw={steer.get('raw')} "
          f"angle={steer.get('angle_deg')} range={live['range']}")
    print("     pedals " + ", ".join(f"{k}={v.get('raw')}({v.get('axis')})" for k, v in live["pedals"].items()))
    print(f"     gear={live['gear']} hat={live['hat']} buttons_pressed="
          f"{[k for k, v in live['buttons'].items() if v]}")
    print(f"     sysfs range={sysfs.get('range', {}).get('value')} "
          f"combine_pedals={sysfs.get('combine_pedals', {}).get('value')} "
          f"leds_mask={sysfs.get('leds', {}).get('mask')}")
    print(f"     uart={data['uart']['status']} {data['uart']['path']} uptime_ms={tel['uptime_ms']} "
          f"shifter={tel['shifter'] and {k: tel['shifter'][k] for k in ('x', 'y', 'gear')}} "
          f"resets={tel['resets']}")
    caps = data["capabilities"]
    print("     capabilities: " + ", ".join(f"{k}={'via ' + v['via'] if v['available'] else 'NO'}"
                                            for k, v in caps.items()))
    check(not data["ffb"]["active"], "no active forces")
    if args.require_device:
        check(live["connected"] and steer.get("raw") is not None, "live evdev axes")
        check(sysfs.get("range", {}).get("value") is not None, "sysfs range readable")
        check(data["uart"]["status"] == "open" and tel["uptime_ms"], "UART telemetry parsed")
        check(not tel["resets"], "no ESP32 reset observed")

    frame = asyncio.run(ws_frame(args.url))
    check(frame.get("type") == "state" and "live" in frame, "WebSocket /ws state frame")
    print("SMOKE", "OK" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
