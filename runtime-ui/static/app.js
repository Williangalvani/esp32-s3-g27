/* G27 Runtime UI — plain JS, no dependencies. */
(() => {
  "use strict";
  const $ = (s, el = document) => el.querySelector(s);
  const $$ = (s, el = document) => [...el.querySelectorAll(s)];
  const h = (tag, attrs = {}, ...kids) => {
    const e = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs)) {
      if (k === "class") e.className = v; else if (k.startsWith("on")) e.addEventListener(k.slice(2), v);
      else if (v !== undefined && v !== null) e.setAttribute(k, v);
    }
    for (const k of kids) e.append(k instanceof Node ? k : document.createTextNode(String(k)));
    return e;
  };
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

  const S = { status: null, caps: {}, sysfs: {}, ffb: {}, live: null, telemetry: null, devices: null,
              udev: "", wsOk: false, lines: [], buttonEls: {}, userDragging: new Set() };

  // ------------------------------------------------------------- toast/API
  let toastTimer;
  function toast(msg, kind = "", ms = 3800) {
    const t = $("#toast");
    t.textContent = msg; t.className = "show " + kind;
    clearTimeout(toastTimer); toastTimer = setTimeout(() => (t.className = ""), ms);
  }
  async function api(path, body) {
    try {
      const r = await fetch(path, body === undefined ? {} : {
        method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
      const data = await r.json().catch(() => ({}));
      if (!r.ok || data.ok === false) {
        toast("✖ " + (data.error || r.statusText) + (data.udev_rules ? "\n→ veja as regras udev no painel Dispositivo" : ""), "bad");
        return null;
      }
      return data;
    } catch (e) { toast("✖ " + e, "bad"); return null; }
  }

  // ------------------------------------------------------------- STOP
  let ws;
  async function stopAll() {
    try { if (ws && ws.readyState === 1) ws.send(JSON.stringify({ cmd: "stop" })); } catch (e) {}
    $("#const-slider").value = 0; $("#const-out").textContent = "0%";
    const r = await api("/api/ffb/stop", { reason: "ui" });
    if (r) toast("■ Todas as forças paradas" + (r.raw_stop_sent ? " (+ stop cru hidraw)" : ""), "ok");
  }
  $("#stop-top").onclick = stopAll; $("#stop-big").onclick = stopAll;
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") { e.preventDefault(); stopAll(); } });

  // ------------------------------------------------------------- RESET ESP32
  // Only this button (after confirm()) sends POST /api/reset-esp32. Progress
  // (waiting -> reconnected / timeout) comes from the server via the WS stream.
  const resetBtn = $("#reset-esp");
  const RESET_LABEL = resetBtn.textContent, RESET_TITLE = resetBtn.title;
  let resetBusy = false, resetPosting = false, resetWatching = false, uartUsable = true;
  function setResetBtn(busy, label) {
    resetBusy = busy;
    resetBtn.classList.toggle("busy", busy);
    resetBtn.textContent = label || RESET_LABEL;
    resetBtn.disabled = busy || !uartUsable;
  }
  resetBtn.onclick = async () => {
    if (resetBusy) return;
    if (!confirm("Resetar o ESP32-S3 agora?\n\nO firmware reinicia e roda o HOMING de novo: o volante VAI SE MOVER sozinho.\nMantenha as mãos longe do volante.")) return;
    resetPosting = true; setResetBtn(true, "⟲ Resetando…");
    const r = await api("/api/reset-esp32", { confirm: true });
    resetPosting = false;
    if (!r) { setResetBtn(false); return; }
    resetWatching = true;
    setResetBtn(true, "⟲ Aguardando G27…");
    toast(`⟲ Reset enviado (RTS ${r.hold_ms} ms em ${r.by_id || r.port})\nAguardando o G27 reconectar (homing em andamento)…`, "", 15000);
  };
  function renderReset(R, U) {
    uartUsable = !!U && U.enabled !== false && U.status !== "not_found";
    resetBtn.title = uartUsable ? RESET_TITLE : "⚠ porta UART não encontrada / desabilitada\n" + RESET_TITLE;
    if (resetPosting) return;
    const phase = R && R.phase;
    if (phase === "waiting" || phase === "resetting") {
      if (!resetWatching) resetWatching = true; // e.g. reset started from another tab
      setResetBtn(true, `⟲ Aguardando G27… ${Math.round(R.elapsed_s)}s`);
      return;
    }
    if (resetWatching && phase === "reconnected") toast(`✔ ESP32 reiniciou: G27 reconectado após ${R.reconnected_after_s}s`, "ok", 6000);
    else if (resetWatching && phase === "timeout") toast("✖ G27 não reconectou após o reset — verifique o USB / log da UART", "bad", 10000);
    else if (resetWatching && phase === "error") toast("✖ Reset falhou: " + (R.error || "erro"), "bad", 8000);
    resetWatching = false;
    setResetBtn(false);
  }

  // ------------------------------------------------------------- build static UI
  function buildButtons(meta) {
    const box = $("#buttons"); box.innerHTML = ""; S.buttonEls = {};
    for (const b of meta) {
      const el = h("div", { class: "btn", title: `${b.id} · evdev ${b.code}` }, h("b", {}, b.id), b.label);
      box.append(el); S.buttonEls[b.id] = el;
    }
  }
  function buildPresets(presets) {
    const box = $("#range-presets"); box.innerHTML = "";
    for (const p of presets) box.append(h("button", { onclick: () => { setRangeSlider(p); applyRange(p); } }, p + "°"));
  }
  const EFFECTS = [
    { type: "spring", name: "Mola (spring)", def: 25, extra: "deadband" },
    { type: "damper", name: "Amortecedor (damper)", def: 25 },
    { type: "friction", name: "Atrito (friction)", def: 20 },
    { type: "sine", name: "Senoide / periódico", def: 20, extra: "period" },
  ];
  function buildEffects() {
    const box = $("#effects");
    for (const ef of EFFECTS) {
      const out = h("output", {}, ef.def + "%");
      const slider = h("input", { type: "range", min: 0, max: 100, value: ef.def, oninput: (e) => (out.textContent = e.target.value + "%") });
      const dur = h("select", {}, ...[1, 2, 3, 5].map((d) => { const o = h("option", {}, d); if (d === 3) o.selected = true; return o; }));
      let extra = null;
      if (ef.extra === "period") extra = h("label", { class: "small" }, "período ", h("input", { type: "text", value: "200", size: 4, class: "mono", "data-k": "period_ms" }), " ms");
      if (ef.extra === "deadband") extra = h("label", { class: "small" }, "deadband ", h("input", { type: "text", value: "2", size: 3, class: "mono", "data-k": "deadband" }));
      const btn = h("button", { class: "primary", onclick: async () => {
        const body = { type: ef.type, strength: +slider.value, duration_s: +dur.value };
        if (extra) { const i = $("input", extra); body[i.dataset.k] = +i.value; }
        const r = await api("/api/ffb/effect", body);
        if (r) toast(`▶ ${ef.name}: ${Math.round(r.applied * 100)}% via ${r.backend}` + (r.packet ? ` [${r.packet}]` : "") + (r.evdev ? `\nevdev: ${r.evdev}` : ""), "ok");
      } }, "Testar");
      box.append(h("div", { class: "group", "data-cap": ef.type },
        h("div", { class: "group-head" }, h("h3", {}, ef.name), h("span", { class: "capbadge" })),
        h("div", { class: "row" }, slider, out),
        h("div", { class: "row" }, h("label", { class: "small" }, "dur. ", dur, " s"), extra || "", btn)));
    }
  }
  const RAW_PRESETS = [
    ["f3 00 00 00 00 00 00", "Parar todos os slots (0xf3)"],
    ["13 00 00 00 00 00 00", "Parar slot F0"],
    ["11 08 90 80 00 00 00", "Constante leve → (slot F0)"],
    ["11 08 70 80 00 00 00", "Constante leve ← (slot F0)"],
    ["f5 00 00 00 00 00 00", "Autocenter OFF (default spring off)"],
    ["14 00 00 00 00 00 00", "Default spring ON"],
    ["f8 12 1f 00 00 00 00", "LEDs RPM todos acesos"],
    ["f8 12 00 00 00 00 00", "LEDs RPM apagados"],
    ["f8 81 84 03 00 00 00", "Range 900°"],
    ["f8 81 c8 00 00 00 00", "Range 200°"],
    ["21 0b 7d 82 33 00 40", "Mola hi-res fraca (slot F1)"],
  ];
  function buildRawPresets() {
    const sel = $("#raw-preset");
    sel.append(h("option", { value: "" }, "presets…"));
    for (const [hex, name] of RAW_PRESETS) sel.append(h("option", { value: hex }, `${name} — ${hex}`));
    sel.onchange = () => { if (sel.value) $("#raw-hex").value = sel.value; sel.value = ""; };
  }
  const AXES = ["ABS_X", "ABS_Y", "ABS_Z", "ABS_RX", "ABS_RY", "ABS_RZ"];
  const ROLES = { steering: "Direção", throttle: "Acelerador", brake: "Freio", clutch: "Embreagem" };
  function buildMapping(cfg) {
    const box = $("#mapping"); box.innerHTML = "";
    for (const [role, label] of Object.entries(ROLES)) {
      const sel = h("select", { "data-role": role }, ...AXES.map((a) => { const o = h("option", {}, a); if (cfg.axes[role] === a) o.selected = true; return o; }));
      const inv = h("input", { type: "checkbox", "data-role": role });
      inv.checked = !!cfg.invert[role];
      const send = () => api("/api/config/mapping", { axes: { [role]: sel.value }, invert: { [role]: inv.checked } }).then((r) => r && toast("Mapeamento salvo", "ok"));
      sel.onchange = send; inv.onchange = send;
      box.append(h("span", {}, label), sel, h("label", { class: "switch small" }, inv, h("span"), "inverter"));
    }
  }

  // ------------------------------------------------------------- config controls
  function setRangeSlider(v) { $("#range-slider").value = v; $("#range-out").textContent = v + "°"; }
  async function applyRange(v) {
    const r = await api("/api/range", { degrees: +v });
    if (r) toast(`Range → ${r.range}° via ${r.via}`, "ok");
  }
  $("#range-slider").oninput = (e) => setRangeSlider(e.target.value);
  $("#range-apply").onclick = () => applyRange($("#range-slider").value);
  for (const el of ["#range-slider", "#ac-slider", "#gain-slider", "#const-slider"]) {
    $(el).addEventListener("pointerdown", () => S.userDragging.add(el));
    $(el).addEventListener("pointerup", () => setTimeout(() => S.userDragging.delete(el), 1500));
  }

  let ledMask = 0;
  $$("#leds .led").forEach((b) => (b.onclick = async () => {
    const m = ledMask ^ (1 << +b.dataset.i);
    const r = await api("/api/leds", { mask: m });
    if (r) { ledMask = r.mask; renderLeds(ledMask); }
  }));
  $("#led-sweep").onclick = () => api("/api/leds/sweep", { step_s: 0.1, cycles: 2 }).then((r) => r && toast("Varredura dos LEDs iniciada", "ok"));
  $("#led-off").onclick = () => api("/api/leds", { mask: 0 }).then((r) => r && renderLeds((ledMask = 0)));
  function renderLeds(m) {
    $$("#leds .led").forEach((b) => b.classList.toggle("on", !!(m & (1 << +b.dataset.i))));
    $("#led-mask").textContent = "máscara 0x" + m.toString(16).padStart(2, "0");
  }

  $("#ac-slider").oninput = (e) => ($("#ac-out").textContent = e.target.value + "%");
  $("#ac-apply").onclick = async () => {
    const r = await api("/api/autocenter", { strength: +$("#ac-slider").value });
    if (r) toast(`Autocenter ${r.autocenter}% via ${r.backend}` + (r.clamped ? " (limitado)" : ""), "ok");
  };
  $("#gain-slider").oninput = (e) => ($("#gain-out").textContent = e.target.value + "%");
  $("#gain-apply").onclick = async () => {
    const r = await api("/api/gain", { gain: +$("#gain-slider").value });
    if (r) toast(`Ganho ${r.gain}%`, "ok");
  };
  $("#combine").onchange = async (e) => {
    const r = await api("/api/combine_pedals", { enabled: e.target.checked });
    if (!r) e.target.checked = !e.target.checked;
  };

  // ------------------------------------------------------------- constant force
  let liveTimer = null;
  const constSlider = $("#const-slider");
  async function sendConstant() {
    const lvl = +constSlider.value;
    const r = await api("/api/ffb/constant", { level: lvl, duration_s: +$("#const-dur").value });
    if (r && !r.stopped) toast(`▶ Constante ${Math.round(r.applied * 100)}% via ${r.backend}` + (r.clamped ? " (limitada)" : "") + ` · auto-stop ${r.duration}s`, "ok");
  }
  constSlider.oninput = () => {
    $("#const-out").textContent = constSlider.value + "%";
    if ($("#const-live").checked) { clearTimeout(liveTimer); liveTimer = setTimeout(sendConstant, 80); }
  };
  $("#const-apply").onclick = sendConstant;
  $("#const-zero").onclick = () => { constSlider.value = 0; $("#const-out").textContent = "0%"; api("/api/ffb/constant", { level: 0 }); };

  // ------------------------------------------------------------- raw
  $("#raw-send").onclick = async () => {
    const r = await api("/api/ffb/raw", { hex: $("#raw-hex").value, allow_unsafe: $("#raw-unsafe").checked });
    if (r) $("#raw-result").textContent = `enviado: ${r.sent}\n${r.description}${r.clamped ? "\n(parâmetros limitados por segurança)" : ""}${r.watchdog ? "\nwatchdog: auto-stop ativo" : ""}`;
  };

  // ------------------------------------------------------------- udev
  $("#udev-copy").onclick = async () => {
    try { await navigator.clipboard.writeText(S.udev); toast("Regras copiadas", "ok"); }
    catch { const r = document.createRange(); r.selectNodeContents($("#udev-rules")); getSelection().removeAllRanges(); getSelection().addRange(r); toast("Selecionado — Ctrl+C"); }
  };
  function showUdev() { const d = $("#udev-box"); d.open = true; d.scrollIntoView({ behavior: "smooth" }); }

  // ------------------------------------------------------------- log
  const logEl = $("#log");
  const MAX_LOG = 1500;
  $("#log-clear").onclick = () => { S.lines = []; renderLog(true); };
  $("#log-filter").oninput = () => renderLog(true);
  $("#log-hide-periodic").onchange = () => renderLog(true);
  function lineVisible(l) {
    const f = $("#log-filter").value.toLowerCase();
    if ($("#log-hide-periodic").checked && (l.type === "shifter" || l.type === "buttons")) return false;
    return !f || l.line.toLowerCase().includes(f);
  }
  function lineEl(l) {
    const d = new Date(l.t * 1000);
    const ts = d.toLocaleTimeString("pt-BR", { hour12: false }) + "." + String(d.getMilliseconds()).padStart(3, "0");
    const div = h("div", { class: "t-" + l.type }); div.innerHTML = `<span class="ts">${ts}</span>${esc(l.line)}`;
    return div;
  }
  function renderLog(full, newLines = []) {
    if ($("#log-pause").checked && !full) return;
    const atBottom = logEl.scrollTop + logEl.clientHeight >= logEl.scrollHeight - 30;
    if (full) {
      logEl.innerHTML = "";
      const frag = document.createDocumentFragment();
      for (const l of S.lines) if (lineVisible(l)) frag.append(lineEl(l));
      logEl.append(frag);
    } else {
      const frag = document.createDocumentFragment();
      for (const l of newLines) if (lineVisible(l)) frag.append(lineEl(l));
      logEl.append(frag);
      while (logEl.childElementCount > MAX_LOG) logEl.firstElementChild.remove();
    }
    $("#log-count").textContent = `${S.lines.length} linhas`;
    if (atBottom || full) logEl.scrollTop = logEl.scrollHeight;
  }
  $("#log-pause").onchange = (e) => { if (!e.target.checked) renderLog(true); };

  // ------------------------------------------------------------- renderers
  const pct = (v) => (v == null ? "—" : Math.round(v * 100) + "%");
  function setPill(id, cls, text) { const p = $(id); p.className = "pill " + cls; if (text) p.textContent = text; }

  function renderLive(L) {
    S.live = L;
    setPill("#pill-g27", L.connected ? "ok" : "bad", L.connected ? "G27 conectado" : "G27 desconectado");
    const st = L.steering || {};
    if (st.raw != null) {
      $("#wheel-rot").setAttribute("transform", `rotate(${st.angle_deg})`);
      $("#angle").textContent = (st.angle_deg > 0 ? "+" : "") + st.angle_deg.toFixed(1) + "°";
      $("#steer-raw").textContent = `raw ${st.raw} / ${st.max} · ${st.axis}`;
      const c = st.centered;
      const f = $("#steer-fill");
      f.style.left = (c < 0 ? 50 + c * 50 : 50) + "%"; f.style.width = Math.abs(c) * 50 + "%";
    } else { $("#angle").textContent = "—"; $("#steer-raw").textContent = "sem dados"; }
    $("#range-label").textContent = `range ${L.range}° (±${L.range / 2}°)`;
    for (const role of ["clutch", "brake", "throttle"]) {
      const p = L.pedals[role] || {}, el = $(`.pedal[data-role=${role}]`);
      $(".fill", el).style.height = (p.value == null ? 0 : p.value * 100) + "%";
      $(".pv", el).textContent = pct(p.value);
      $(".pr", el).textContent = p.raw == null ? "—" : `${p.axis} ${p.raw}`;
    }
    const b = L.buttons || {};
    for (const [id, el] of Object.entries(S.buttonEls)) el.classList.toggle("on", !!b[id]);
    $("#paddle-left").classList.toggle("on", !!b.B6);
    $("#paddle-right").classList.toggle("on", !!b.B5);
    const hat = L.hat || { x: 0, y: 0 };
    $("#d-up").classList.toggle("on", hat.y < 0); $("#d-down").classList.toggle("on", hat.y > 0);
    $("#d-left").classList.toggle("on", hat.x < 0); $("#d-right").classList.toggle("on", hat.x > 0);
    $("#gear").textContent = L.gear || "—";
    highlightGear(L.connected ? L.gear : null);
  }

  // H-pattern highlight follows the live evdev gear (works without UART debug logs).
  const GEAR_ZONE = { "1": "1", "2": "2", "3": "3", "4": "4", "5": "5", "6": "6R", R: "6R" };
  function highlightGear(gear) {
    const zone = GEAR_ZONE[gear];
    $$(".hpattern .zones rect[data-gear]").forEach((r) => r.classList.toggle("on", r.dataset.gear === zone));
  }

  // Map the UART shifter position into the 300x220 H-pattern viewBox.
  // Current firmware logs raw 12-bit ADC (0..4095): columns = Y (left 0 -> right 4095),
  // rows = X (odd gears 1/3/5 at high X = top). Older firmware logged signed -1000..1000
  // (+X = top, -Y = left); detected by a negative value.
  const HP_W = 300, HP_H = 220;
  const clamp01 = (v) => Math.min(1, Math.max(0, v));
  function shifterDotPos(sh) {
    const x = Number(sh.x) || 0, y = Number(sh.y) || 0;
    let nx, ny;
    if (x < 0 || y < 0) {
      nx = clamp01((y + 1000) / 2000);
      ny = clamp01((1000 - x) / 2000);
    } else {
      nx = clamp01(y / 4095);
      ny = 1 - clamp01(x / 4095);
    }
    return [nx * HP_W, ny * HP_H];
  }

  function renderShifter(T) {
    const sh = T && T.shifter, dot = $("#shifter-dot");
    // Highlighting is owned by renderLive (L.gear); don't touch it here.
    if (!sh) {
      $("#shifter-xy").textContent = "X — Y — (sem UART)";
      dot.setAttribute("cx", HP_W / 2); dot.setAttribute("cy", HP_H / 2);
      dot.classList.add("stale");
      return;
    }
    const age = Date.now() / 1000 - sh.t;
    const [dx, dy] = shifterDotPos(sh);
    dot.setAttribute("cx", dx.toFixed(1)); dot.setAttribute("cy", dy.toFixed(1));
    dot.classList.toggle("stale", age > 3);
    $("#shifter-xy").textContent = "X " + sh.x + " Y " + sh.y + " · down " + sh.down + " · fw: " + sh.gear + " (UART, " + age.toFixed(1) + "s)";
    $("#gear-src").textContent = "evdev · firmware diz " + sh.gear;
  }

  function capBadges() {
    for (const g of $$("[data-cap]")) {
      const c = S.caps[g.dataset.cap]; if (!c) continue;
      const badge = $(".capbadge", g);
      g.classList.toggle("disabled", !c.available);
      $$("input, button, select", g).forEach((el) => (el.disabled = !c.available));
      let reason = $(".reason", g);
      if (!c.available) {
        badge.className = "capbadge bad"; badge.textContent = "indisponível · regra udev";
        badge.onclick = showUdev;
        if (!reason) { reason = h("div", { class: "reason" }); g.insertBefore(reason, g.children[1]); }
        reason.textContent = "⚠ " + c.reason;
      } else {
        badge.className = "capbadge ok"; badge.textContent = "via " + c.via; badge.onclick = null;
        if (reason) reason.remove();
      }
    }
  }

  function renderSysfs(sys) {
    S.sysfs = sys || {};
    const r = S.sysfs.range && S.sysfs.range.value;
    $("#range-cur").textContent = r ? r + "°" : "—";
    if (r && !S.userDragging.has("#range-slider")) setRangeSlider(r);
    const cp = S.sysfs.combine_pedals && S.sysfs.combine_pedals.value;
    $("#combine-cur").textContent = cp ?? "—";
    if (cp != null) $("#combine").checked = cp === "1";
    if (S.sysfs.leds) { ledMask = S.sysfs.leds.mask; renderLeds(ledMask); }
  }

  function renderFfb(F) {
    S.ffb = F;
    $("#ffb-limits").textContent = `limite de segurança: ${F.max_force_pct}% · constante auto-stop ${F.constant_timeout_s}s · efeitos ${F.effect_timeout_s}s`;
    $("#ac-slider").max = F.max_force_pct;
    $("#ac-cur").textContent = F.autocenter_pct == null ? "desconhecido" : F.autocenter_pct + "%";
    $("#gain-cur").textContent = F.gain_pct == null ? "desconhecido" : F.gain_pct + "%";
    const act = Object.entries(F.active || {});
    const box = $("#active-forces");
    box.innerHTML = act.length ? "" : "nenhuma";
    for (const [k, v] of act) box.append(h("span", { class: "forcechip" }, `${k} · ${v.backend} · ${v.remaining_s}s`));
  }

  function permTags(p) {
    if (!p) return '<span class="tag na">n/d</span>';
    if (!p.exists) return '<span class="tag no">ausente</span>';
    return `<span class="tag ${p.readable ? "ok" : "no"}">R</span><span class="tag ${p.writable ? "ok" : "no"}">W</span>` +
      `<span class="muted">${p.mode || ""} ${p.owner || ""}:${p.group || ""}</span>`;
  }
  function renderDevices(D) {
    S.devices = D; S.udev = D.udev_rules; $("#udev-rules").textContent = D.udev_rules;
    const rows = [];
    const P = D.paths || {}, perm = D.permissions || {};
    rows.push(["evdev", P.event, permTags(perm.event)]);
    rows.push(["joystick", P.js, permTags(perm.js)]);
    rows.push(["hidraw", P.hidraw, permTags(perm.hidraw)]);
    rows.push(["UART", (D.uart && D.uart.by_id) || P.uart, permTags(perm.uart)]);
    rows.push(["sysfs HID", P.sysfs, D.hid ? `driver ${esc(D.hid.driver || "?")}` : ""]);
    if (D.hid) {
      for (const [k, v] of Object.entries(D.hid.attrs || {})) rows.push([`· ${k}`, `${v.value}`, permTags(v)]);
      for (const l of D.hid.leds || []) rows.push([`· ${l.name.split("::")[1]}`, `brightness ${l.brightness}`, permTags(l)]);
    }
    if (D.esp_jtag_ports && D.esp_jtag_ports.length) rows.push(["ESP JTAG (ignorado)", D.esp_jtag_ports.join(", "), ""]);
    $("#perm-table tbody").innerHTML = rows.map(([k, v, p]) => `<tr><td>${esc(k)}</td><td class="mono">${esc(v ?? "—")}</td><td>${p}</td></tr>`).join("");
    const u = D.usb;
    $("#usb-info").textContent = u ? `USB ${u.idVendor}:${u.idProduct} · bus ${u.busnum} dev ${u.devnum} · porta ${u.port} · serial ${u.serial} · ${u.speed} Mb/s` : "USB: G27 não encontrado";
    setPill("#pill-evdev", D.evdev ? (D.evdev.writable ? "ok" : "warn") : "bad", D.evdev ? (D.evdev.writable ? "evdev RW" : "evdev RO") : "evdev ✖");
    setPill("#pill-hidraw", D.hidraw_open ? "ok" : "warn", D.hidraw_open ? "hidraw RW" : "hidraw sem acesso");
  }

  function fmtUptime(ms) { if (ms == null) return "—"; const s = ms / 1000; return s < 120 ? s.toFixed(1) + " s" : `${Math.floor(s / 60)} min ${Math.round(s % 60)} s`; }
  function renderTelemetry(T, U) {
    S.telemetry = T;
    renderShifter(T);
    const dl = $("#telemetry"), kv = [];
    kv.push(["UART", `${U.status} · ${U.path || "—"} · ${U.bytes} bytes` + (U.last_line_age_s != null ? ` · última linha há ${U.last_line_age_s}s` : "") +
      (U.other_users && U.other_users.length ? ` · em uso por ${U.other_users.map((x) => x.comm + "#" + x.pid).join(",")}` : "")]);
    kv.push(["Uptime ESP32", fmtUptime(T.uptime_ms)]);
    kv.push(["Resets vistos", T.resets.length ? T.resets.map((r) => `${r.reason} @${new Date(r.t * 1000).toLocaleTimeString("pt-BR")}`).join(", ") : "nenhum"]);
    const sh = T.shifter;
    kv.push(["Shifter", sh ? `X=${sh.x} Y=${sh.y} down=${sh.down} neutro=${sh.neutral} marcha=${sh.gear} botões=0x${sh.buttons.toString(16)}` : "—"]);
    kv.push(["BTN_CTRL", Object.entries(T.button_ctrl).map(([pl, v]) => `PL${pl}=0x${v.state.toString(16).padStart(4, "0")}`).join(" ") || "—"]);
    kv.push(["Range (firmware)", T.wheel_range ? `${T.wheel_range.degrees}° (norm ${T.wheel_range.normalized})` : "—"]);
    const hm = T.homing;
    kv.push(["Homing", hm.stage ? hm.stage + (hm.result ? ` · L=${hm.result.left} R=${hm.result.right} C=${hm.result.center} range=${hm.result.range}` : "") : "—"]);
    kv.push(["'not initialized'", T.wheel_not_initialized]);
    kv.push(["force_current", T.force_current ?? "—"]);
    kv.push(["Força por slot", Object.entries(T.force_eval).map(([s, v]) => `F${s}:${v.force}`).join(" ") || "—"]);
    kv.push(["Parser", `${T.stats.lines} linhas · ${T.stats.parsed} ok · ${T.stats.garbled} truncadas · ${T.stats.unparsed} cruas`]);
    dl.innerHTML = kv.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join("");
    $("#range-fw").textContent = T.wheel_range ? T.wheel_range.degrees + "°" : "—";
    const fw = $("#fw-ffb");
    const counts = Object.entries(T.ffb_counts).map(([k, v]) => `${k}×${v}`).join("  ");
    fw.textContent = (counts || "nenhum comando visto") + "\n" +
      T.ffb_events.slice(-8).map((e) => `${new Date(e.t * 1000).toLocaleTimeString("pt-BR")} ${e.cmd}${e.mask != null ? " mask=" + e.mask : ""}${e.args ? " " + e.args.join(",") : ""}`).join("\n");
    const resetPill = $("#pill-reset");
    resetPill.hidden = !T.resets.length; resetPill.className = "pill bad";
  }

  function renderUart(U) {
    const cls = U.status === "open" ? (U.last_line_age_s != null && U.last_line_age_s < 5 ? "ok" : "warn") : U.status === "yielded" ? "warn" : "bad";
    const label = { open: "UART lendo", yielded: "UART cedida", not_found: "UART ausente", no_permission: "UART sem permissão", error: "UART erro", closed: "UART fechada" }[U.status] || U.status;
    setPill("#pill-uart", cls, label);
  }

  // ------------------------------------------------------------- websocket
  function connect() {
    ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
    ws.onopen = () => { S.wsOk = true; setPill("#pill-ws", "ok", "WS"); };
    ws.onclose = () => { S.wsOk = false; setPill("#pill-ws", "bad", "WS ✖"); setTimeout(connect, 1500); };
    ws.onerror = () => ws.close();
    ws.onmessage = (ev) => {
      let m; try { m = JSON.parse(ev.data); } catch { return; }
      if (m.type !== "state") return;
      renderLive(m.live);
      renderFfb(m.ffb);
      renderUart(m.uart);
      renderReset(m.esp_reset, m.uart);
      if (m.capabilities) { S.caps = m.capabilities; capBadges(); }
      if (m.sysfs) renderSysfs(m.sysfs);
      if (m.telemetry) renderTelemetry(m.telemetry, m.uart);
      if (m.devices) renderDevices(m.devices);
      if (m.log) {
        S.lines.push(...m.log);
        if (S.lines.length > MAX_LOG) S.lines.splice(0, S.lines.length - MAX_LOG);
        renderLog(false, m.log);
      }
    };
  }

  async function init() {
    buildEffects(); buildRawPresets();
    const st = await api("/api/status");
    if (st) {
      buildButtons(st.buttons_meta); buildPresets(st.range_presets); buildMapping(st.config);
      S.caps = st.capabilities; capBadges(); renderSysfs(st.sysfs); renderFfb(st.ffb);
      renderDevices(st.devices); renderTelemetry(st.telemetry, st.uart); renderLive(st.live);
      renderReset(st.esp_reset, st.uart);
      $("#gain-slider").value = st.ffb.gain_pct ?? 100; $("#gain-out").textContent = $("#gain-slider").value + "%";
    }
    connect();
  }
  init();
})();
