const byId = id => document.getElementById(`demo-${id}`);
const launch = byId("start");
const status = byId("status");
const recording = byId("recording");
const video = byId("video");
const mobile = matchMedia("(pointer: coarse) and (hover: none)").matches;
let close = null;
let busy = false;

async function load(url, kind) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`Recurso no disponible: ${url}`);
  return response[kind]();
}

async function profile() {
  const response = await fetch(new URL("../site-config.json", import.meta.url));
  if (response.status === 404) {
    status.textContent = "Este servidor muestra los archivos fuente, sin los datos de la demo. " +
      "Para ver la versión completa en local, inicia el servidor con «make web».";
    return null;
  }
  if (!response.ok) throw new Error(`No se pudo leer la configuración del sitio (${response.status})`);
  const config = await response.json();
  if (!config.live_demo) {
    status.textContent = "Esta publicación no incluye la demo. Puedes ejecutarla en local con «make web».";
    return null;
  }
  return config;
}

function showRecording() {
  if (recording.hidden) {
    video.poster = new URL("../media/edge-demo.jpg", import.meta.url).href;
    video.src = new URL("../media/edge-demo.mp4", import.meta.url).href;
    recording.hidden = false;
  }
}

video.addEventListener("error", () => {
  recording.hidden = true;
  status.textContent = "No se pudo cargar la grabación. Para regenerarla en local, usa «make web-video».";
}, { once: true });

function closeLive() {
  close?.();
  close = null;
  launch.textContent = "Iniciar demo";
  launch.setAttribute("aria-expanded", "false");
}

async function startLive() {
  if (busy) return;
  busy = true;
  byId("launch").hidden = false;
  launch.disabled = true;
  status.textContent = "Preparando la demo en vivo…";
  try {
    if (!(await profile())) {
      byId("launch").hidden = true;
      return;
    }
    const { start } = await import("./player.js");
    close = await start({ load, byId, onError: () => {
      closeLive();
      launch.textContent = "Reintentar demo";
      status.textContent = "Se interrumpió la simulación. Puedes ver la grabación o volver a intentarlo.";
      showRecording();
    } });
    video.pause();
    recording.hidden = true;
    launch.textContent = "Cerrar demo";
    launch.setAttribute("aria-expanded", "true");
  } catch (error) {
    console.error(error);
    status.textContent = "La demo en vivo requiere WebGL 2 y conexión a internet. Puedes ver la grabación.";
    launch.textContent = "Reintentar demo";
    showRecording();
  } finally {
    busy = false;
    launch.disabled = false;
  }
}

launch.addEventListener("click", () => {
  if (close) {
    closeLive();
    status.textContent = "";
  } else {
    void startLive();
  }
});

if (mobile) {
  profile().then(config => {
    if (config) showRecording();
  }).catch(error => {
    console.error(error);
    status.textContent = "No se pudo cargar la grabación.";
  });
} else {
  void startLive();
}
