// Dashboard screenshots with headless Chrome, Chromium, or Edge over the DevTools protocol.
// Set BROWSER_BIN to an executable path or a command on PATH to override browser discovery.
//   node scripts/screenshot.mjs <url> <out.png> <width> <height> <scale> [waitMs] [mobile] [fullPage] [openSettings]
// openSettings=1 unfolds the "Show settings" panel in this browser only.
import { spawn } from "node:child_process";
import { addAbortListener, on, once } from "node:events";
import { accessSync, constants, mkdtempSync, readFileSync, rmSync, statSync, writeFileSync } from "node:fs";
import { delimiter, join, resolve } from "node:path";
import { setTimeout as sleep } from "node:timers/promises";

const [url, out, w = "1600", h = "1000", scale = "2", wait = "4000", mobile = "0", full = "1", openSettings = "0"] = process.argv.slice(2);
if (!url || !out || ![w, h].every((n) => Number.isSafeInteger(+n) && +n > 0) ||
    !Number.isFinite(+scale) || +scale <= 0 || !Number.isInteger(+wait) || +wait < 0 || +wait > 2 ** 31 - 1) {
  throw new Error("Usage: screenshot.mjs <url> <out.png> [width height scale waitMs mobile fullPage openSettings]");
}
if (typeof WebSocket !== "function") {
  throw new Error("Enable Node's WebSocket with --experimental-websocket or use Node 22 or newer");
}

const mac = [
  ["Google Chrome", "Google Chrome"],
  ["Chromium", "Chromium"],
  ["Microsoft Edge", "Microsoft Edge"],
].map(([app, bin]) => `/Applications/${app}.app/Contents/MacOS/${bin}`);
const override = process.env.BROWSER_BIN;
const candidates = override ? [override] : [
  "google-chrome", "google-chrome-stable", "chromium", "chromium-browser",
  "microsoft-edge", "microsoft-edge-stable", ...mac,
];
const browser = candidates.flatMap((bin) => bin.includes("/") ? [resolve(bin)] :
  (process.env.PATH ?? "").split(delimiter).map((dir) => resolve(dir, bin))).find((path) => {
  try {
    accessSync(path, constants.X_OK);
    return statSync(path).isFile();
  } catch {
    return false;
  }
});
if (!browser) throw new Error(override ? `Cannot execute BROWSER_BIN: ${override}` :
  "Chrome, Chromium, or Edge was not found. Set BROWSER_BIN to its executable.");

const timeoutMs = 15_000;
const lifetime = new AbortController();
const onInterrupt = () => {
  process.exitCode = 130;
  lifetime.abort(new Error("Interrupted by SIGINT"));
};
const onTerminate = () => {
  process.exitCode = 143;
  lifetime.abort(new Error("Interrupted by SIGTERM"));
};
const bounded = (operation) => {
  const timer = AbortSignal.timeout(timeoutMs);
  const signal = AbortSignal.any([lifetime.signal, timer]);
  return [signal, () => new Error(`${operation} timed out after ${timeoutMs} ms`)];
};

// Chromium creates a Unix socket under TMPDIR, whose path has a short OS limit.
const profile = mkdtempSync("/tmp/dalilsense-browser-");
let child, exited, ws;
let stderr = "";
process.on("SIGINT", onInterrupt);
process.on("SIGTERM", onTerminate);
try {
  child = spawn(browser, [
    "--headless=new", "--remote-debugging-port=0", `--user-data-dir=${profile}`,
    "--no-first-run", "--hide-scrollbars", "about:blank",
  ], {
    detached: true, stdio: ["ignore", "ignore", "pipe"],
    env: { ...process.env, TMPDIR: profile },
  });
  child.stderr.setEncoding("utf8").on("data", (chunk) => { stderr = (stderr + chunk).slice(-4000); });
  exited = new Promise((resolveExit) => {
    child.once("error", (error) => {
      lifetime.abort(new Error(`Could not launch ${browser}: ${error.message}`));
      resolveExit();
    });
    child.once("exit", (code, signal) => {
      lifetime.abort(new Error(`Browser exited (${signal ?? code})${stderr ? `:\n${stderr.trim()}` : ""}`));
      resolveExit();
    });
  });

  // Chromium publishes the port allocated to this profile after starting CDP.
  const [startup, startupTimeout] = bounded("Waiting for the browser DevTools page");
  let target;
  try {
    while (!target) {
      startup.throwIfAborted();
      try {
        const port = readFileSync(join(profile, "DevToolsActivePort"), "utf8").split("\n")[0];
        if (/^\d+$/.test(port)) {
          const response = await fetch(`http://127.0.0.1:${port}/json/list`, { signal: startup });
          if (response.ok) {
            target = (await response.json()).find((t) => t.type === "page" && t.webSocketDebuggerUrl);
          }
        }
      } catch {
        // The port file or HTTP endpoint may still be starting up.
      }
      if (!target) await sleep(100, undefined, { signal: startup });
    }
  } catch {
    throw lifetime.signal.reason ?? startupTimeout();
  }

  ws = new WebSocket(target.webSocketDebuggerUrl);
  ws.addEventListener("error", () => lifetime.abort(new Error("DevTools WebSocket failed")));
  ws.addEventListener("close", () => lifetime.abort(new Error("DevTools WebSocket closed")));
  const [connecting, connectTimeout] = bounded("Connecting to DevTools");
  try {
    await once(ws, "open", { signal: connecting });
  } catch {
    throw lifetime.signal.reason ?? connectTimeout();
  }

  let id = 0;
  const send = async (method, params = {}) => {
    const requestId = ++id;
    const [signal, commandTimeout] = bounded(method);
    signal.throwIfAborted();
    let onMessage, onAbort;
    try {
      return await new Promise((resolveReply, reject) => {
        onMessage = ({ data }) => {
          try {
            const reply = JSON.parse(data);
            if (reply.id !== requestId) return;
            if (reply.error) reject(new Error(`${method}: ${reply.error.message}`));
            else resolveReply(reply.result);
          } catch (error) {
            reject(new Error(`${method}: invalid DevTools response`, { cause: error }));
          }
        };
        ws.addEventListener("message", onMessage);
        onAbort = addAbortListener(signal, () => reject(lifetime.signal.reason ?? commandTimeout()));
        ws.send(JSON.stringify({ id: requestId, method, params }));
      });
    } finally {
      ws.removeEventListener("message", onMessage);
      onAbort?.[Symbol.dispose]();
    }
  };

  await send("Page.enable");
  await send("Emulation.setDeviceMetricsOverride", { width: +w, height: +h, deviceScaleFactor: +scale, mobile: mobile === "1" });
  await send("Page.setLifecycleEventsEnabled", { enabled: true });
  const [loading, loadTimeout] = bounded(`Loading ${url}`);
  const messages = on(ws, "message", { signal: loading });
  try {
    const navigation = await send("Page.navigate", { url });
    if (navigation.errorText) throw new Error(`Page.navigate ${url}: ${navigation.errorText}`);
    if (navigation.loaderId) {
      for await (const [{ data }] of messages) {
        const { method, params } = JSON.parse(data);
        if (method === "Page.lifecycleEvent" && params.name === "load" && params.loaderId === navigation.loaderId) break;
      }
    }
  } catch (error) {
    if (error.name === "AbortError") throw lifetime.signal.reason ?? loadTimeout();
    throw error;
  } finally {
    await messages.return();
  }
  await sleep(+wait, undefined, { signal: lifetime.signal });
  if (openSettings === "1") {
    const settings = await send("Runtime.evaluate", { expression: "document.getElementById('sensor-settings').open = true" });
    if (settings.exceptionDetails) throw new Error("Could not open the sensor-settings panel");
    await sleep(1500, undefined, { signal: lifetime.signal });
  }
  let clip;
  if (full === "1") {
    const metrics = await send("Page.getLayoutMetrics");
    clip = { x: 0, y: 0, width: +w, height: Math.ceil(metrics.cssContentSize.height), scale: 1 };
  }
  const shot = await send("Page.captureScreenshot", { format: "png", captureBeyondViewport: full === "1", ...(clip ? { clip } : {}) });
  writeFileSync(out, Buffer.from(shot.data, "base64"));
  console.log("wrote", out, clip ? `${clip.width}x${clip.height}` : `${w}x${h}`);
} catch (error) {
  console.error(error.name === "AbortError" ? lifetime.signal.reason.message : error.message);
  process.exitCode ||= 1;
} finally {
  ws?.close();
  if (child?.pid) {
    // Signal the process group so browser subprocesses also exit.
    for (const signal of ["SIGTERM", "SIGKILL"]) {
      try {
        process.kill(-child.pid, signal);
      } catch (error) {
        if (error.code !== "ESRCH") throw error;
        break;
      }
      await Promise.race([exited, sleep(2000, undefined, { ref: false })]);
    }
  }
  rmSync(profile, { recursive: true, force: true });
  process.off("SIGINT", onInterrupt);
  process.off("SIGTERM", onTerminate);
}
