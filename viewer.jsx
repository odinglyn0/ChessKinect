import React, { useEffect, useRef, useState } from "react";
import { createRoot } from "react-dom/client";
import "./viewer.css";

const cameras = {
  rgb: { name: "RGB", number: 1, height: 480, spectrum: "Visible · ≈380–780 nm" },
  ir: { name: "Raw IR", number: 2, height: 488, spectrum: "IR emitter · ≈830 nm" },
  depth: { name: "IR depth", number: 2, height: 480, spectrum: "IR emitter · ≈830 nm" },
};

const record = {
  status: 0,
  rgb: 1,
  depth: 2,
  ir: 3,
  changed: 4,
};

const layouts = {
  dual: { label: "RGB + Depth", key: "D" },
  "ir-depth": { label: "IR + Depth", key: "I" },
  "rgb-ir": { label: "RGB + IR" },
  "rgb-depth-ir": { label: "RGB + Depth + IR" },
};

const viewNames = [...Object.keys(layouts), "rgb", "ir"];
const selectionChanged = "Another tab changed the camera selection";
const staleAfterMs = 500;

class ViewChanged extends Error {}

async function loadViews(signal) {
  const response = await fetch("/api/views", { cache: "no-store", signal });
  if (!response.ok) throw new Error("Cannot read camera layouts");
  const views = await response.json();
  for (const name of viewNames) {
    const { feeds, reason } = views[name] ?? {};
    if (
      !Array.isArray(feeds) ||
      !feeds.length ||
      new Set(feeds).size !== feeds.length ||
      !feeds.every((mode) => typeof mode === "string" && Object.hasOwn(cameras, mode)) ||
      (reason !== null && (typeof reason !== "string" || !reason.trim()))
    ) {
      views[name] = { feeds: [], reason: "Unavailable with this driver." };
    }
  }
  return views;
}

function createOutput(canvas, mode) {
  canvas.width = 640;
  canvas.height = cameras[mode].height;
  const context = canvas.getContext("2d", { alpha: false, desynchronized: true });
  const image = context.createImageData(canvas.width, canvas.height);
  image.data.fill(255);
  const bytes = canvas.width * canvas.height * (mode === "rgb" ? 3 : 1);
  return {
    mode,
    context,
    image,
    writing: new Uint8Array(bytes),
    latest: new Uint8Array(bytes),
    timestamp: -1n,
    expiry: null,
    dirty: false,
    sampleStart: null,
    count: 0,
  };
}

function drawFrame(output) {
  const { context, image, mode, latest: pixels } = output;
  const rgba = image.data;
  if (mode === "rgb") {
    for (
      let source = 0, target = 0;
      source < pixels.length;
      source += 3, target += 4
    ) {
      rgba[target] = pixels[source];
      rgba[target + 1] = pixels[source + 1];
      rgba[target + 2] = pixels[source + 2];
    }
  } else {
    for (
      let source = 0, target = 0;
      source < pixels.length;
      source += 1, target += 4
    ) {
      rgba[target] = rgba[target + 1] = rgba[target + 2] = pixels[source];
    }
  }
  context.putImageData(image, 0, 0);
}

function createParser(outputs, schedule, report) {
  const header = new Uint8Array(16);
  const fields = new DataView(header.buffer);
  const message = new Uint8Array(4096);
  const decoder = new TextDecoder();
  let buffer = header;
  let length = header.length;
  let written = 0;
  let output;

  return function consume(chunk) {
    let offset = 0;
    while (offset < chunk.length) {
      const size = Math.min(length - written, chunk.length - offset);
      buffer.set(chunk.subarray(offset, offset + size), written);
      offset += size;
      written += size;
      if (written < length) return;
      written = 0;

      if (buffer === header) {
        const type = header[0];
        if (type === record.changed) throw new ViewChanged();
        length = fields.getUint32(4, true);
        output = outputs[type];
        if (type === record.status && length <= message.length) {
          buffer = message;
        } else if (output && length === output.writing.length) {
          buffer = output.writing;
        } else {
          throw new Error("Unexpected camera record");
        }
        if (length > 0) continue;
      }

      if (buffer === message) {
        if (length) report(decoder.decode(message.subarray(0, length)));
      } else {
        const timestamp = fields.getBigUint64(8, true);
        if (timestamp > output.timestamp) {
          output.timestamp = timestamp;
          output.writing = output.latest;
          output.latest = buffer;
          output.dirty = true;
          schedule(output);
        }
      }
      buffer = header;
      length = header.length;
    }
  };
}

async function streamCameras(feeds, canvases, response, signal, setFrames) {
  if (response.status === 409) throw new ViewChanged();
  if (!response.ok) {
    throw new Error("Capture unavailable");
  }
  if (signal.aborted) return;

  const outputs = {};
  for (const mode of feeds) {
    outputs[record[mode]] = createOutput(canvases[mode].current, mode);
  }
  const panels = Object.values(outputs);
  let scheduled = null;

  function paint(now) {
    scheduled = null;
    if (signal.aborted) return;
    for (const panel of panels) {
      if (!panel.dirty) continue;
      drawFrame(panel);
      panel.dirty = false;
      const elapsed = now - panel.sampleStart;
      if (panel.sampleStart !== null) {
        panel.count++;
        if (elapsed < 1000) continue;
      }
      const fps = panel.count ? ((1000 * panel.count) / elapsed).toFixed(1) : null;
      panel.sampleStart = now;
      panel.count = 0;
      setFrames((current) => ({
        ...current,
        [panel.mode]: { ready: true, fps },
      }));
    }
  }

  function schedule(panel) {
    clearTimeout(panel.expiry);
    panel.expiry = setTimeout(() => {
      if (signal.aborted) return;
      markWaiting(panel, "Waiting for fresh frames");
    }, staleAfterMs);
    if (scheduled === null) scheduled = requestAnimationFrame(paint);
  }

  function markWaiting(panel, error) {
    clearTimeout(panel.expiry);
    panel.dirty = false;
    panel.sampleStart = null;
    panel.count = 0;
    setFrames((current) =>
      current[panel.mode]?.error === error ? current : { ...current, [panel.mode]: { error } },
    );
  }

  function report(error) {
    for (const panel of panels) {
      panel.timestamp = -1n;
      markWaiting(panel, error);
    }
  }

  const consume = createParser(outputs, schedule, report);
  const reader = response.body.getReader();
  try {
    while (!signal.aborted) {
      const { done, value } = await reader.read();
      if (done) throw new Error("Camera stream closed");
      if (!signal.aborted) consume(value);
    }
  } finally {
    if (scheduled !== null) cancelAnimationFrame(scheduled);
    for (const panel of panels) clearTimeout(panel.expiry);
    reader.releaseLock();
  }
}

function CameraPanel({ mode, canvas, frame, waiting }) {
  const camera = cameras[mode];
  const ready = Boolean(frame?.ready);
  return (
    <section className="camera-panel" aria-label={`${camera.name} camera`}>
      <header className="camera-header">
        <h2><span>Camera {camera.number}</span> {camera.name}</h2>
        <span className="rate" data-ready={ready}>
          {ready ? "Live" : "Waiting"}
          {frame?.fps && ` · ${frame.fps} fps`}
        </span>
      </header>
      <div className="stage">
        <canvas
          ref={canvas}
          aria-label={`Live ${camera.name} frame`}
          hidden={!ready}
        />
        {!ready && (
          <span className="status" role="status">
            {waiting || frame?.error || `Waiting for ${camera.name}`}
          </span>
        )}
      </div>
      <footer className="metadata">
        <span>{camera.spectrum}</span>
        <span>{ready && `640 × ${camera.height}`}</span>
      </footer>
    </section>
  );
}

function Capture({ view, feeds, modeQueue }) {
  const [frames, setFrames] = useState({});
  const [status, setStatus] = useState("");
  const [attempt, setAttempt] = useState(0);
  const canvases = { rgb: useRef(null), ir: useRef(null), depth: useRef(null) };

  useEffect(() => {
    const controller = new AbortController();
    const { signal } = controller;
    let retry;

    async function changeMode() {
      if (signal.aborted) return;
      return fetch(`/api/stream-v2?view=${view}`, {
        method: "POST",
        cache: "no-store",
        signal,
      });
    }

    async function start() {
      try {
        modeQueue.current = modeQueue.current.then(changeMode, changeMode);
        const response = await modeQueue.current;
        if (signal.aborted) return;
        if (response.status === 422) {
          const { reason } = await response.json();
          if (!signal.aborted) setStatus(reason);
          return;
        }
        setStatus("");
        await streamCameras(feeds, canvases, response, signal, setFrames);
      } catch (error) {
        if (signal.aborted) return;
        controller.abort();
        setFrames({});
        if (error instanceof ViewChanged) {
          setStatus(selectionChanged);
        } else {
          setStatus("Reconnecting to viewer");
          retry = setTimeout(() => setAttempt((value) => value + 1), 600);
        }
      }
    }

    start();
    return () => {
      controller.abort();
      clearTimeout(retry);
    };
  }, [view, feeds, attempt, modeQueue]);

  return (
    <>
      <div className="panels" style={{ "--columns": feeds.length }} data-ir={feeds.includes("ir")}>
        {feeds.map((mode) => (
          <CameraPanel
            key={mode}
            mode={mode}
            canvas={canvases[mode]}
            frame={frames[mode]}
            waiting={status}
          />
        ))}
      </div>
      {status === selectionChanged ? (
        <button className="resume" onClick={() => setAttempt((value) => value + 1)}>
          Resume this view
        </button>
      ) : (
        <div className="capture-note">
          {feeds.length > 1 && (
            <span>
              {feeds.includes("ir") && feeds.includes("depth")
                ? "IR intensity and depth · same sensor"
                : "Concurrent streams"}
            </span>
          )}
          {feeds.includes("depth") && <span>Depth · bright = near, black = no reading</span>}
        </div>
      )}
    </>
  );
}

function Controls({ views, view, single, select, switchCamera }) {
  const reasons = [...new Set(viewNames.map((name) => views?.[name].reason).filter(Boolean))];
  const canSwitch = views?.rgb.reason === null && views?.ir.reason === null;

  function button(name, label, key) {
    const reason = views?.[name].reason;
    return (
      <button
        key={name}
        type="button"
        disabled={reason !== null}
        title={reason || undefined}
        aria-describedby={reason ? `reason-${reasons.indexOf(reason)}` : undefined}
        aria-pressed={view === name}
        onClick={() => select(name)}
      >
        {label} {key && <kbd>{key}</kbd>}
      </button>
    );
  }

  return (
    <div className="controls">
      <div className="selector layouts" role="group" aria-label="Concurrent streams">
        {Object.entries(layouts).map(([name, { label, key }]) => button(name, label, key))}
      </div>
      <div className="selector" role="group" aria-label="Camera selection">
        {button("rgb", "RGB", "1")}
        <input
          aria-label="Select camera"
          aria-valuetext={cameras[single].name}
          type="range"
          min="0"
          max="1"
          step="1"
          disabled={!canSwitch}
          value={single === "ir" ? 1 : 0}
          onChange={(event) => select(event.target.value === "1" ? "ir" : "rgb")}
        />
        {button("ir", "IR", "2")}
        <button type="button" disabled={!canSwitch} onClick={switchCamera}>
          Switch <kbd>V</kbd>
        </button>
      </div>
      {reasons.map((reason, index) => (
        <div className="availability" key={reason} id={`reason-${index}`}>{reason}</div>
      ))}
    </div>
  );
}

function Viewer() {
  const [views, setViews] = useState(null);
  const [view, setView] = useState(null);
  const [failed, setFailed] = useState(false);
  const [single, setSingle] = useState("rgb");
  const modeQueue = useRef(Promise.resolve());
  const feeds = views?.[view]?.feeds;

  useEffect(() => {
    const controller = new AbortController();
    const { signal } = controller;
    loadViews(signal).then((options) => {
      if (signal.aborted) return;
      setViews(options);
      setView(viewNames.find((name) => options[name].reason === null));
      if (options.rgb.reason !== null && options.ir.reason === null) setSingle("ir");
    }).catch(() => {
      if (!signal.aborted) setFailed(true);
    });
    return () => controller.abort();
  }, []);

  function select(next) {
    if (views?.[next]?.reason !== null) return;
    if (next === "rgb" || next === "ir") setSingle(next);
    setView(next);
  }

  function switchCamera() {
    select(single === "rgb" ? "ir" : "rgb");
  }

  useEffect(() => {
    function onKey(event) {
      if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
      if (event.code === "KeyV") switchCamera();
      else if (event.code === "KeyC" || event.code === "KeyD") select("dual");
      else if (event.code === "KeyI") select("ir-depth");
      else if (event.key === "1") select("rgb");
      else if (event.key === "2") select("ir");
      else return;
      event.preventDefault();
    }
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [views, single]);

  return (
    <main data-columns={feeds?.length} data-view={view}>
      <header className="titlebar">
        <h1>Kinect camera viewer</h1>
        <span>Xbox 360</span>
      </header>
      <section className="viewer" aria-label="Kinect video">
        {feeds ? (
          <Capture key={view} view={view} feeds={feeds} modeQueue={modeQueue} />
        ) : (
          <div className="setup" role="status">
            {failed
              ? "Could not load camera layouts"
              : views ? "No camera layouts available" : "Reading camera layouts"}
            {(failed || views) && <button onClick={() => window.location.reload()}>Retry</button>}
          </div>
        )}
        <Controls views={views} view={view} single={single} select={select} switchCamera={switchCamera} />
      </section>
    </main>
  );
}

createRoot(document.getElementById("root")).render(<Viewer />);
