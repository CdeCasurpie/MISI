// Both imports are lazy: this module is started only after the user enables the demo.
const PYODIDE = "https://cdn.jsdelivr.net/pyodide/v0.28.3/full/";
let handle;
let demo;

async function init(config, archiveURL) {
  self.postMessage({ type: "loading", text: "Cargando el entorno Python y NumPy…" });
  const archive = fetch(archiveURL).then(response => {
    if (!response.ok) throw new Error(`No se pudo cargar el controlador (${response.status})`);
    return response.arrayBuffer();
  });
  const runtime = import(`${PYODIDE}pyodide.mjs`).then(async ({ loadPyodide }) => {
    const pyodide = await loadPyodide({ indexURL: PYODIDE });
    await pyodide.loadPackage("numpy");
    return pyodide;
  });
  const [pyodide, bundle] = await Promise.all([runtime, archive]);
  pyodide.FS.mkdir("/misi");
  pyodide.unpackArchive(bundle, "zip", { extractDir: "/misi" });
  pyodide.FS.writeFile("/misi/station.json", JSON.stringify(config));
  pyodide.runPython(`
import json
import sys
sys.path.insert(0, "/misi")
from lab.web_demo import WebDemo
with open("/misi/station.json", encoding="utf-8") as stream:
    demo = WebDemo(json.load(stream))
`);
  demo = pyodide.globals.get("demo");
  handle = demo.handle;
}

function frame(message) {
  const start = performance.now();
  const meta = JSON.parse(handle(JSON.stringify(message)));
  const proxy = demo.pose;
  const view = proxy.getBuffer("f32");
  let pose;
  try {
    pose = view.data.slice();
  } finally {
    view.release();
    proxy.destroy();
  }
  self.postMessage({ type: "frame", meta, pose, workMs: performance.now() - start }, [pose.buffer]);
}

self.onmessage = async ({ data }) => {
  try {
    if (data.type === "init") {
      await init(data.config, data.archiveURL);
      frame({ type: "reset", mode: "free", debug: false });
    } else if (handle) {
      frame(data);
    }
  } catch (error) {
    console.error(error);
    self.postMessage({ type: "error" });
  }
};
