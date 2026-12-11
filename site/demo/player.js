const STATES = {
  idle: "En reposo", locomote: "En movimiento", edge_inspect: "Inspeccionando el borde",
  jump_prep: "Preparando salto", airborne: "En el aire", land: "Aterrizando", sit: "Sentado",
};
const KEYSET = new Set(["KeyW", "KeyA", "KeyS", "KeyD", "Space", "KeyC", "KeyR",
  "ShiftLeft", "ShiftRight", "ControlLeft", "ControlRight"]);
const STATION = new URL("../demo-data/", import.meta.url);
const number = new Intl.NumberFormat("es", { maximumFractionDigits: 2 });

export async function start({ load, byId, onError }) {
  const [config, mesh, { createScene }] = await Promise.all([
    load(new URL("station.json", STATION), "json"),
    load(new URL("mesh.bin", STATION), "arrayBuffer"),
    import("./scene.js"),
  ]);
  if (config.format !== 1) throw new Error("Versión de estación no compatible");
  const canvas = byId("canvas");
  const lab = byId("lab"), status = byId("status"), result = byId("result"), reading = byId("reading");
  const free = byId("free"), benchmark = byId("benchmark"), reset = byId("reset");
  const pause = byId("pause"), debug = byId("debug");
  const touch = lab.querySelector(".demo-touch");
  const scene = createScene(canvas, config, mesh);
  const worker = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
  const listeners = new AbortController();
  const listen = (element, event, handler, options = {}) =>
    element.addEventListener(event, handler, { ...options, signal: listeners.signal });
  const held = new Set();
  const pressed = new Map();
  let frameId, ticker, observer, ready = false, visible = false, disposed = false, paused = false, drag;
  let current = null, activeMode = "free", nextMode = null, inFlight = "init";
  let jump = false, sit = false, dirty = false, lastDraw = 0, lastTick = 0, acc = 0, lastReport = 0;
  let sampleStart = 0, sampleTick = 0, delivered = 0;

  function clearInput() {
    held.clear();
    pressed.clear();
    jump = sit = false;
  }

  function dispose() {
    if (disposed) return;
    disposed = true;
    cancelAnimationFrame(frameId);
    clearInterval(ticker);
    observer?.disconnect();
    listeners.abort();
    worker.terminate();
    scene.dispose();
    lab.hidden = true;
  }

  function togglePause(value) {
    paused = value;
    pause.setAttribute("aria-pressed", String(value));
    pause.textContent = value ? "Reanudar" : "Pausar";
    acc = 0;
    clearInput();
  }

  function changeMode(mode) {
    togglePause(false);
    nextMode = mode;
    free.setAttribute("aria-pressed", String(mode === "free"));
    benchmark.setAttribute("aria-pressed", String(mode === "benchmark"));
    touch.hidden = mode === "benchmark";
    result.textContent = mode === "benchmark" ? "Ejecutando z5_borde con el controlador Python del navegador…" : "";
    canvas.focus({ preventScroll: true });
  }

  function keyDown(code) {
    if (code === "Space") jump = true;
    if (code === "KeyC") sit = true;
  }

  function direction() {
    const down = key => held.has(key) || [...pressed.values()].includes(key);
    const { forward, right } = scene.basis();
    const z = Number(down("KeyW")) - Number(down("KeyS"));
    const x = Number(down("KeyD")) - Number(down("KeyA"));
    const norm = Math.hypot(x, z) || 1;
    return {
      move: [(z * forward[0] + x * right[0]) / norm, (z * forward[1] + x * right[1]) / norm],
      gait: down("ShiftLeft") || down("ShiftRight") ? "run" :
        down("ControlLeft") || down("ControlRight") ? "sneak" : "walk",
    };
  }

  function send(command) {
    inFlight = command.type;
    worker.postMessage({ ...command, debug: debug.checked });
    dirty = false;
  }

  function report(now) {
    if (now - lastReport < 200 || !current) return;
    lastReport = now;
    const span = now - sampleStart;
    if (span >= 1500) {
      delivered = (current.tick - sampleTick) * 1000 / span;
      sampleStart = now;
      sampleTick = current.tick;
    }
    const { tick, dt, total, state, speed, jumps, falls } = current;
    const time = activeMode === "benchmark" ?
      `${number.format(tick * dt)} / ${number.format(total * dt)} s` : `${number.format(tick * dt)} s`;
    reading.textContent = `${STATES[state] || state} · ${number.format(speed)} m/s · ${time}` +
      ` · ${jumps} saltos · ${falls} caídas no pedidas` +
      (!paused && !current.result && delivered > 0 ? ` · ${Math.round(delivered)}/120 Hz` : "");
  }

  function update() {
    const now = performance.now();
    const elapsed = lastTick ? (now - lastTick) / 1000 : 0;
    lastTick = now;
    if (visible && !document.hidden && current) {
      if (!paused && !current.result && !nextMode) acc = Math.min(acc + elapsed, .18);
      if (!inFlight) {
        if (nextMode) {
          activeMode = nextMode;
          nextMode = null;
          acc = 0;
          send({ type: "reset", mode: activeMode });
        } else {
          const count = !paused && !current.result ? Math.min(12, Math.floor(acc / current.dt)) : 0;
          if (count || dirty) {
            const move = direction();
            send({ type: "advance", count, ...move, jump: count > 0 && jump, sit: count > 0 && sit });
            if (count) jump = sit = false;
            acc -= count * current.dt;
          }
        }
      }
      report(now);
    } else {
      acc = 0; // no catch-up burst when returning to the tab or viewport
      sampleStart = now;
      sampleTick = current?.tick ?? 0;
      delivered = 0;
    }
  }

  function draw(now) {
    if (visible && !document.hidden && current && (!lastDraw || now - lastDraw >= 31)) {
      scene.draw(lastDraw ? Math.min((now - lastDraw) / 1000, .15) : 0);
      lastDraw = now;
    }
    frameId = requestAnimationFrame(draw);
  }

  const started = new Promise((resolve, reject) => {
    const timeout = setTimeout(() => {
      if (!ready) reject(new Error("Tiempo de espera agotado al cargar el motor Python"));
    }, 90000);
    const fail = () => {
      clearTimeout(timeout);
      if (ready) onError();
      else reject(new Error("El worker de la simulación no pudo iniciarse"));
    };
    worker.onerror = fail;
    worker.onmessage = ({ data }) => {
      if (data.type === "error") return fail();
      if (data.type === "loading") {
        status.textContent = data.text;
        return;
      }
      if (data.type !== "frame") return;
      const command = inFlight;
      inFlight = null;
      current = data.meta;
      const snap = command === "reset" || command === "init";
      scene.pose(data.pose, current, snap);
      if (snap) {
        lastReport = 0;
        sampleTick = 0;
        sampleStart = performance.now();
        delivered = 0;
        reading.textContent = STATES[current.state] || current.state;
      }
      if (current.result && !nextMode) {
        const { metrics, fails, drift_mm: drift, close: matches, state_changes: states } = current.result;
        const outcomes = fails.length ? `No cumple: ${fails.join("; ")}.` : "Cumple todas las expectativas.";
        result.textContent = `${outcomes} ${metrics.saltos_ok} salto(s), ${metrics.caidas_no_pedidas} caídas, ` +
          `${number.format(metrics.penetracion_max_mm)} mm de penetración. ` +
          `Comparación con escritorio: ${matches ? "dentro" : "fuera"} de tolerancia ` +
          `(${number.format(drift)} mm de diferencia máxima; ${states} estados distintos en los puntos de control).`;
      }
      if (!ready) {
        ready = true;
        clearTimeout(timeout);
        resolve();
      }
    };
    worker.postMessage({ type: "init", config, archiveURL: new URL("controller.zip", STATION).href });
  });

  try {
    await started;
    status.textContent = "";
    lab.hidden = false;
    free.setAttribute("aria-pressed", "true");
    benchmark.setAttribute("aria-pressed", "false");
    pause.setAttribute("aria-pressed", "false");
    pause.textContent = "Pausar";
    debug.checked = false;
    touch.hidden = false;
    result.textContent = "";
    observer = new IntersectionObserver(([entry]) => {
      visible = entry.isIntersecting;
      if (!visible) {
        clearInput();
        lastTick = lastDraw = acc = 0;
      }
    }, { rootMargin: "64px" });
    observer.observe(canvas);
    listen(free, "click", () => changeMode("free"));
    listen(benchmark, "click", () => changeMode("benchmark"));
    listen(reset, "click", () => changeMode(nextMode ?? activeMode));
    listen(pause, "click", () => togglePause(!paused));
    listen(debug, "change", () => { dirty = true; });
    listen(canvas, "keydown", event => {
      const { code } = event;
      if (!KEYSET.has(code) || event.altKey || event.metaKey) return;
      event.preventDefault();
      if (code === "KeyR" && !event.repeat) changeMode(nextMode ?? activeMode);
      if (activeMode !== "free" || paused) return;
      held.add(code);
      if (!event.repeat) keyDown(code);
    });
    listen(canvas, "keyup", event => { held.delete(event.code); });
    listen(canvas, "blur", () => held.clear());
    listen(window, "blur", clearInput);
    listen(document, "visibilitychange", clearInput);
    listen(canvas, "webglcontextlost", () => onError());
    listen(canvas, "pointerdown", event => {
      canvas.focus({ preventScroll: true });
      canvas.setPointerCapture(event.pointerId);
      drag = event.pointerId;
    });
    listen(canvas, "pointermove", event => {
      if (drag === event.pointerId) scene.rotate(event.movementX, event.movementY);
    });
    listen(canvas, "lostpointercapture", event => {
      if (drag === event.pointerId) drag = null;
    });
    listen(canvas, "wheel", event => {
      if (document.activeElement !== canvas || event.ctrlKey) return;
      event.preventDefault();
      scene.zoom(event.deltaY);
    }, { passive: false });
    for (const button of touch.querySelectorAll("button")) {
      listen(button, "pointerdown", event => {
        if (paused || activeMode !== "free") return;
        button.setPointerCapture(event.pointerId);
        pressed.set(event.pointerId, button.dataset.move);
        keyDown(button.dataset.move);
      });
      listen(button, "lostpointercapture", event => { pressed.delete(event.pointerId); });
      listen(button, "click", event => {
        if (event.detail === 0 && !paused && activeMode === "free") keyDown(button.dataset.move);
      });
    }
    ticker = setInterval(update, 1000 / 60);
    frameId = requestAnimationFrame(draw);
    return dispose;
  } catch (error) {
    dispose();
    throw error;
  }
}
