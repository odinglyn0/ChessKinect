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
  heldRgb: 5,
  heldIr: 6,
};

const feeds = {
  dual: { rgb: record.rgb, depth: record.depth },
  pair: { rgb: record.heldRgb, ir: record.ir },
  "pair-rgb": { rgb: record.rgb, ir: record.heldIr },
  rgb: { rgb: record.rgb },
  ir: { ir: record.ir },
};

const selectionChanged = "Another tab changed the camera selection";

class ViewChanged extends Error {}

function createOutput(canvas, mode, type) {
  canvas.width = 640;
  canvas.height = cameras[mode].height;
  const context = canvas.getContext("2d", { alpha: false, desynchronized: true });
  const image = context.createImageData(canvas.width, canvas.height);
  image.data.fill(255);
  const bytes = canvas.width * canvas.height * (mode === "rgb" ? 3 : 1);
  return {
    mode,
    held: type === record.heldRgb || type === record.heldIr,
    context,
    image,
    writing: new Uint8Array(bytes),
    latest: new Uint8Array(bytes),
    timestamp: -1n,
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
          schedule();
        }
      }
      buffer = header;
      length = header.length;
    }
  };
}

async function streamCameras(view, canvases, response, signal, setFrames) {
  if (response.status === 409) throw new ViewChanged();
  if (!response.ok) {
    throw new Error("Capture unavailable");
  }
  if (signal.aborted) return;

  const outputs = {};
  for (const [mode, type] of Object.entries(feeds[view])) {
    outputs[type] = createOutput(canvases[mode].current, mode, type);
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
        [panel.mode]: { ready: true, held: panel.held, fps },
      }));
    }
  }

  function schedule() {
    if (scheduled === null) scheduled = requestAnimationFrame(paint);
  }

  function report(error) {
    for (const panel of panels) {
      panel.dirty = false;
      panel.sampleStart = null;
      panel.count = 0;
      panel.timestamp = -1n;
      setFrames((current) =>
        current[panel.mode]?.error === error ? current : { ...current, [panel.mode]: { error } },
      );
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
    reader.releaseLock();
  }
}

function CameraPanel({ mode, canvas, frame, waiting }) {
  const camera = cameras[mode];
  const ready = Boolean(frame?.ready);
  const held = Boolean(frame?.held);
  return (
    <section className="camera-panel" aria-label={`${camera.name} camera`}>
      <header className="camera-header">
        <h2><span>Camera {camera.number}</span> {camera.name}</h2>
        <span className="rate" data-ready={ready} data-held={held}>
          {!ready ? "Waiting" : held ? "Held snapshot" : "Live"}
          {!held && frame?.fps && ` · ${frame.fps} fps`}
        </span>
      </header>
      <div className="stage">
        <canvas
          ref={canvas}
          aria-label={`${held ? "Held" : "Live"} ${camera.name} frame`}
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

function Capture({ view, modeQueue, comparing }) {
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
      return fetch(`/api/stream?view=${view}`, {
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
        setStatus("");
        await streamCameras(view, canvases, response, signal, setFrames);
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
  }, [view, attempt, modeQueue]);

  return (
    <>
      <div className="panels">
        {Object.keys(feeds[view]).map((mode) => (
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
          {view === "dual" && (
            <>
              <span>Concurrent streams</span>
              <span>Depth · bright = near, black = no reading</span>
            </>
          )}
          {comparing && (
            <>
              <span>RGB and raw IR share one video channel</span>
              <span>Press V to swap the live feed</span>
            </>
          )}
        </div>
      )}
    </>
  );
}

function Viewer() {
  const [view, setView] = useState("dual");
  const [single, setSingle] = useState("rgb");
  const modeQueue = useRef(Promise.resolve());
  const previous = useRef("dual");
  const comparing = view === "pair" || view === "pair-rgb";
  const live = comparing ? (view === "pair" ? "ir" : "rgb") : single;

  function select(next) {
    if (next === "rgb" || next === "ir") setSingle(next);
    setView(next);
  }

  function toggleComparison() {
    if (comparing) {
      select(previous.current);
    } else {
      previous.current = view;
      select(view === "ir" ? "pair-rgb" : "pair");
    }
  }

  function chooseCamera(mode) {
    if (comparing) select(mode === "rgb" ? "pair-rgb" : "pair");
    else select(mode);
  }

  function switchCamera() {
    chooseCamera(live === "rgb" ? "ir" : "rgb");
  }

  useEffect(() => {
    function onKey(event) {
      if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
      if (event.code === "KeyV") switchCamera();
      else if (event.code === "KeyC") toggleComparison();
      else if (event.code === "KeyD") select("dual");
      else if (event.key === "1") select("rgb");
      else if (event.key === "2") select("ir");
      else return;
      event.preventDefault();
    }
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [view, single]);

  return (
    <main className={view === "dual" || comparing ? "two-up" : "single"} data-view={view}>
      <header className="titlebar">
        <h1>Kinect camera viewer</h1>
        <span>Xbox 360</span>
      </header>
      <section className="viewer" aria-label="Kinect video">
        <Capture key={view} view={view} modeQueue={modeQueue} comparing={comparing} />
        <div className="controls">
          <div className="selector" role="group" aria-label="Both cameras">
            <button type="button" aria-pressed={view === "dual"} onClick={() => select("dual")}>
              RGB + Depth <kbd>D</kbd>
            </button>
            <button type="button" aria-pressed={comparing} onClick={toggleComparison}>
              Compare RGB + IR <kbd>C</kbd>
            </button>
          </div>
          <div className="selector" role="group" aria-label="Camera selection">
            <button type="button" aria-pressed={view === "rgb"} onClick={() => select("rgb")}>
              RGB <kbd>1</kbd>
            </button>
            <input
              aria-label={comparing ? "Select live camera" : "Select camera"}
              aria-valuetext={cameras[live].name}
              type="range"
              min="0"
              max="1"
              step="1"
              value={live === "ir" ? 1 : 0}
              onChange={(event) => chooseCamera(event.target.value === "1" ? "ir" : "rgb")}
            />
            <button type="button" aria-pressed={view === "ir"} onClick={() => select("ir")}>
              IR <kbd>2</kbd>
            </button>
            <button type="button" onClick={switchCamera}>
              {comparing ? "Swap live" : "Switch"} <kbd>V</kbd>
            </button>
          </div>
        </div>
      </section>
    </main>
  );
}

createRoot(document.getElementById("root")).render(<Viewer />);
