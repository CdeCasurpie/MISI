const toggle = document.getElementById("report-toggle");
const reader = document.getElementById("report-reader");
const pdf = document.getElementById("report-open");
const frame = reader.querySelector("iframe");

toggle.hidden = false;
toggle.addEventListener("click", () => {
  const opening = reader.hidden;
  if (opening && !frame.hasAttribute("src")) frame.src = pdf.href;
  reader.hidden = !opening;
  toggle.setAttribute("aria-expanded", String(opening));
  toggle.textContent = opening ? "Cerrar lector" : "Leer aquí";
  if (opening) reader.scrollIntoView({ block: "start" });
});
