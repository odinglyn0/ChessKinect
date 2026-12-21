import React, { useEffect, useRef, useState } from "react";
import { createRoot } from "react-dom/client";
import "./viewer.css";

const cameras = [
  { id: "rgb", name: "RGB", spectrum: "Visible spectrum · ≈380–780 nm", number: 1 },
  { id: "ir", name: "Infrared", spectrum: "≈830 nm nominal emitter", number: 2 },
];

function drawFrame(canvas, image, pixels, width, height, mode) {
  const context = canvas.getContext("2d", { alpha: false });
  if (!image || image.width !== width || image.height !== height) {
    canvas.width = width;
    canvas.height = height;
    image = context.createImageData(width, height);
    image.data.fill(255);
  }
  const rgba = image.data;
  if (mode === "rgb") {
    for (let source = 0, target = 0; source < pixels.length; source += 3, target += 4) {
      rgba[target] = pixels[source];
      rgba[target + 1] = pixels[source + 1];
      rgba[target + 2] = pixels[source + 2];
    }
  } else {
    for (let source = 0, target = 0; source < pixels.length; source += 1, target += 4) {
      rgba[target] = rgba[target + 1] = rgba[target + 2] = pixels[source];
    }
  }
  context.putImageData(image, 0, 0);
  return image;
}

function Viewer() {
  const [selected, setSelected] = useState(0);
  const [status, setStatus] = useState("Connecting to Kinect");
  const [dimensions, setDimensions] = useState("");
  const selection = useRef(0);
  const canvas = useRef(null);
  const camera = cameras[selected];

  function select(index) {
    if (selection.current === index) return;
    selection.current = index;
    setSelected(index);
    setDimensions("");
    setStatus(`Switching to ${cameras[index].name}`);
  }

  useEffect(() => {
    function onKey(event) {
      if (event.repeat || event.metaKey || event.ctrlKey || event.altKey) return;
      if (event.code === "KeyV") select(1 - selection.current);
      else if (event.key === "1") select(0);
      else if (event.key === "2") select(1);
      else return;
      event.preventDefault();
    }
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []);

  useEffect(() => {
    const controller = new AbortController();
    const { signal } = controller;
    let active = null;
    let sequence = "0";
    let captureInstance = null;
    let image = null;

    async function stream() {
      while (!signal.aborted) {
        try {
          const desired = cameras[selection.current].id;
          if (active !== desired) {
            const change = await fetch(`/api/mode/${desired}`, { method: "POST", signal });
            if (!change.ok) throw new Error("Camera switch failed");
            active = desired;
            if (cameras[selection.current].id !== active) continue;
          }
          const frame = await fetch(`/api/frame?after=${sequence}`, { signal });
          if (!frame.ok) throw new Error("Frame unavailable");
          const instance = frame.headers.get("X-Capture-Instance");
          if (captureInstance !== null && captureInstance !== instance) {
            captureInstance = instance;
            active = null;
            sequence = "0";
            continue;
          }
          captureInstance = instance;
          if (frame.status === 204) {
            if (cameras[selection.current].id === active) {
              setStatus(
                decodeURIComponent(frame.headers.get("X-Camera-Status") ?? "Waiting for camera"),
              );
            }
            continue;
          }
          sequence = frame.headers.get("X-Frame-Sequence");
          const mode = frame.headers.get("X-Camera-Mode");
          const width = Number(frame.headers.get("X-Frame-Width"));
          const height = Number(frame.headers.get("X-Frame-Height"));
          const pixels = new Uint8Array(await frame.arrayBuffer());
          if (signal.aborted) return;
          if (cameras[selection.current].id !== mode) continue;
          if (pixels.length !== width * height * (mode === "rgb" ? 3 : 1)) {
            throw new Error("Incomplete frame");
          }
          image = drawFrame(canvas.current, image, pixels, width, height, mode);
          setDimensions(`${width} × ${height}`);
          setStatus("");
        } catch {
          if (signal.aborted) return;
          active = null;
          sequence = "0";
          setStatus("Reconnecting to viewer");
          await new Promise((resolve) => setTimeout(resolve, 600));
        }
      }
    }

    stream();
    return () => controller.abort();
  }, []);

  return (
    <main>
      <header className="titlebar">
        <h1>Kinect camera viewer</h1>
        <span className="device">Xbox 360</span>
      </header>
      <section className="viewer" aria-label={`${camera.name} camera`}>
        <div className="toolbar">
          <div className="camera-title">
            <span className="camera-number">Camera {camera.number}</span>
            <h2>{camera.name}</h2>
          </div>
          <div className="metadata">
            <span>{camera.spectrum}</span>
            <span className="resolution">{status ? "" : dimensions}</span>
          </div>
        </div>
        <div className="stage" style={{ aspectRatio: selected === 0 ? "640 / 480" : "640 / 488" }}>
          <canvas ref={canvas} aria-label={`Live ${camera.name} feed`} hidden={Boolean(status)} />
          {status && (
            <span className="status" role="status">
              {status}
            </span>
          )}
        </div>
        <div className="controls">
          <div className="selector">
            <button type="button" aria-pressed={selected === 0} onClick={() => select(0)}>
              RGB
            </button>
            <input
              aria-label="Select camera"
              aria-valuetext={camera.name}
              type="range"
              min="0"
              max="1"
              step="1"
              value={selected}
              onChange={(event) => select(Number(event.target.value))}
            />
            <button type="button" aria-pressed={selected === 1} onClick={() => select(1)}>
              IR
            </button>
          </div>
          <div className="shortcuts">
            <span>
              <kbd>V</kbd> Switch
            </span>
            <span>
              <kbd>1</kbd> RGB
            </span>
            <span>
              <kbd>2</kbd> IR
            </span>
          </div>
        </div>
      </section>
    </main>
  );
}

createRoot(document.getElementById("root")).render(<Viewer />);
