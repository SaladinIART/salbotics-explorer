// CP-P7 smoke test: runs the dashboard's script against stub page objects and feeds it 300 telemetry frames.
// node firmware/web/smoke_test.js   (base_station/tests/test_rover_dashboard.py runs it when Node is installed)
const fs = require("fs");
const html = fs.readFileSync(require("path").join(__dirname, "dashboard.html"), "utf8");
const js = html.match(/<script>([\s\S]*)<\/script>/)[1];
const els = {}, sent = [];
const ctx = new Proxy({}, { get: (t, k) => (k in t ? t[k] : () => {}), set: (t, k, v) => { t[k] = v; return true; } });
function el(id) {
  if (!els[id]) els[id] = { id, value: "0", checked: false, disabled: false, textContent: "", style: {}, dataset: {},
    classList: { add() {}, remove() {}, toggle() {} }, clientWidth: 300, clientHeight: 120, width: 0, height: 0,
    getContext: () => ctx, getBoundingClientRect: () => ({ left: 0, top: 0, width: 300 }), setPointerCapture() {} };
  return els[id];
}
el("vmax").value = "60"; el("cm").value = "50"; el("lspd").value = "40";
global.document = { getElementById: el, querySelectorAll: () => [], documentElement: {}, title: "" };
global.getComputedStyle = () => ({ getPropertyValue: () => "#000" });
global.window = { devicePixelRatio: 2 };
global.location = { host: "192.168.4.1" };
global.requestAnimationFrame = f => f();
global.setTimeout = () => 0; global.setInterval = () => 0; global.clearInterval = () => {};
global.fetch = () => ({ then: () => ({ then: () => ({ catch: () => {} }) }) });
global.WebSocket = function () { this.readyState = 1; this.send = l => sent.push(l); };
eval(js + "\nglobal.__update = update; global.__ws = () => ws;");
for (let i = 0; i < 300; i++) {
  __update({ t: i * 100, v: 7.9, rpm: [80, 79, 81, 80], x: i / 1000, y: 0, th: i, line: i % 3 ? 5 : null,
             tof: i % 5 ? [900, 400, 1200] : null, imu: 1, obst: 1, spid: [0.02, 0.2], lpid: [1.6, 0, 0.1],
             you: 1, taken: 1, nid: i > 100 ? 2 : 1, batt: "ok", mode: "move", note: "Done" });
}
if (els.px.textContent !== "29.9") throw new Error("pose x shown as " + els.px.textContent);
if (els.take.textContent !== "Release control") throw new Error("take button: " + els.take.textContent);
if (els.skp.value !== 0.02) throw new Error("gains not loaded");
els.pad.onpointerdown({ pointerId: 1, clientX: 150, clientY: 0 });
els.pad.onpointerup();
if (sent[sent.length - 1] !== "stop") throw new Error("pad release must send stop, sent " + sent);
// CP-F2: the Forklift card. No forklift: hidden. Lift not homed: height unknown, slider locked. Homed: live height.
if (els.fk.hidden !== true) throw new Error("forklift card shown without a forklift");
const lf = (h, homed, st, load) => ({ t: 0, v: 7.9, rpm: [0, 0, 0, 0], x: 0, y: 0, th: 0, line: null, tof: [900, 900, 60],
  imu: 1, obst: 1, spid: [0.02, 0.2], lpid: [1.6, 0, 0.1], you: 1, taken: 1, nid: 2, batt: "ok", mode: "idle", note: "",
  lift: { h, homed, loop: 1, load, st }, bog: -12.5 });
__update(lf(null, 0, "not homed", null));
if (els.fk.hidden || els.fh.textContent !== "?" || !els.fmm.disabled || els.fhome.disabled || !els.fload.hidden)
  throw new Error("unhomed lift shown wrong");
if (els.fbog.textContent !== "bogie -13°" && els.fbog.textContent !== "bogie -12°") throw new Error("bogie: " + els.fbog.textContent);
__update(lf(42.4, 1, "idle", 1));
if (els.fh.textContent !== "42" || els.fmm.disabled || els.fload.textContent !== "load yes") throw new Error("homed lift shown wrong");
els.fhome.onclick();
els.fmm.value = "35"; els.fmm.onchange();
if (sent.slice(-2).join("|") !== "fhome|fork 35") throw new Error("lift commands: " + sent.slice(-2));
// CP-F8: the Auto job. Idle: Start job on, the rest off; running: Start off, Pause/Take over/Stop on.
const jf = (st, opm) => Object.assign(lf(10, 1, "idle", 0), { opm, job: { a: 45, t: 90, d: 40, step: "carry", st } });
__update(jf("idle", "manual"));
if (els.fjob.hidden || els.jstart.disabled || els.ja.value !== 45 || els.fjst.textContent !== "no job")
  throw new Error("idle job shown wrong");
els.ja.value = "30"; els.jt.value = "-90"; els.jd.value = "20";
els.jstart.onclick();
if (sent[sent.length - 1] !== "job 30 -90 20") throw new Error("start job sent " + sent[sent.length - 1]);
__update(jf("running", "auto job"));
if (!els.jstart.disabled || !els.fmm.disabled || els.fjst.textContent !== "job carry (running)" ||
    els.fopm.textContent !== "mode auto job") throw new Error("running job shown wrong");
// CP-O3: tilt and slip chips (off-road pack, FYP Pro IMU)
__update(Object.assign(jf("idle", "manual"), { tilt: 23.4, tst: "warning", slip: 4, chas: "offroad" }));
if (els.tilt.hidden || els.tilt.textContent !== "tilt 23°" || els.tilt.className !== "chip warn" || els.slip.hidden)
  throw new Error("tilt/slip chips shown wrong");
__update(Object.assign(jf("idle", "manual"), { tilt: null, tst: "unknown", slip: 0 }));
if (!els.tilt.hidden || !els.slip.hidden) throw new Error("tilt/slip chips should hide without the IMU / slip");
els.stop.onclick();
console.log("dashboard smoke OK, sent:", JSON.stringify(sent));
