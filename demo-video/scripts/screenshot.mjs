// Screenshots of the dashboard page with headless Microsoft Edge over the DevTools protocol.
// Only loads the page and waits; it never clicks anything or changes a setting.
//   node scripts/screenshot.mjs <url> <out.png> <width> <height> <scale> [waitMs] [mobile] [fullPage] [openSettings]
// openSettings=1 unfolds the "Show settings" panel in this browser only (the <details> element's open flag).
import { spawn } from "node:child_process";
import { mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

const [url, out, w = "1600", h = "1000", scale = "2", wait = "4000", mobile = "0", full = "1", openSettings = "0"] = process.argv.slice(2);
const port = 9300 + Math.floor(Math.random() * 500);
const prof = mkdtempSync(join(process.env.TMPDIR || tmpdir(), "edge-"));
const edge = spawn("/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
  ["--headless=new", `--remote-debugging-port=${port}`, `--user-data-dir=${prof}`, "--no-first-run", "--hide-scrollbars", "about:blank"],
  { stdio: "ignore" });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let target;
for (let i = 0; i < 50 && !target; i++) {
  await sleep(200);
  try {
    const list = await (await fetch(`http://127.0.0.1:${port}/json`)).json();
    target = list.find((t) => t.type === "page");
  } catch {}
}
const ws = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((r) => (ws.onopen = r));
let id = 0;
const pending = new Map();
ws.onmessage = (m) => {
  const d = JSON.parse(m.data);
  if (d.id && pending.has(d.id)) { pending.get(d.id)(d.result); pending.delete(d.id); }
};
const send = (method, params = {}) => new Promise((r) => { const i = ++id; pending.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
await send("Page.enable");
await send("Emulation.setDeviceMetricsOverride", { width: +w, height: +h, deviceScaleFactor: +scale, mobile: mobile === "1" });
await send("Page.navigate", { url });
await sleep(+wait);
if (openSettings === "1") {
  await send("Runtime.evaluate", { expression: "document.getElementById('sensor-settings').open = true" });
  await sleep(1500);
}
let clip;
if (full === "1") {
  const m = await send("Page.getLayoutMetrics");
  clip = { x: 0, y: 0, width: +w, height: Math.ceil(m.cssContentSize.height), scale: 1 };
}
const shot = await send("Page.captureScreenshot", { format: "png", captureBeyondViewport: full === "1", ...(clip ? { clip } : {}) });
writeFileSync(out, Buffer.from(shot.data, "base64"));
console.log("wrote", out, clip ? `${clip.width}x${clip.height}` : `${w}x${h}`);
ws.close();
edge.kill();
