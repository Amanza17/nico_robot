const $ = (id) => document.getElementById(id);
const FIELDS = {
  lat: { label: "Latitud", type: "number" },
  lon: { label: "Longitud", type: "number" },
  city: { label: "Ciudad", type: "text" },
  ring: { label: "Uso el anillo", type: "checkbox" },
  place: { label: "Dónde sale el perro", type: "select" },
  speed: { label: "Velocidad", type: "select" },
  window: { label: "Con ventana", type: "checkbox" },
};
const LIVE = ["running", "starting", "stopping"];
let data = null;
let selected = null;
const busy = new Set();

async function api(path, body) {
  const response = await fetch(path, body === undefined ? {} : {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
  });
  const payload = await response.json();
  if (!response.ok || payload.ok === false) throw new Error(payload.error || response.statusText);
  return payload;
}

function notice(text) {
  $("notice").textContent = text || "";
  $("notice").classList.toggle("hidden", !text);
}

// What to show for a step: [class, text, is it alive]
function stateOf(step) {
  const session = step.session;
  if (session && LIVE.includes(session.status)) {
    const dead = session.components.filter((c) => c.status === "failed").map((c) => c.name);
    if (session.status === "stopping") return ["starting", "parando", true];
    if (dead.length) return ["failed", `ha caído: ${dead.join(", ")}`, true];
    return session.ready ? ["running", "en marcha", true] : ["starting", "arrancando", true];
  }
  if (data.checks[step.check] === true) return ["running", "ya está abierto", false];
  if (session && session.status === "failed") return ["failed", `ha fallado (código ${session.returncode}); mira el registro`, false];
  return ["stopped", "parado", false];
}

function buildSteps() {
  const saved = JSON.parse(localStorage.getItem("nicoExterior") || "{}");
  for (const step of data.steps) {
    const row = document.createElement("li");
    row.id = `step-${step.id}`;
    row.innerHTML = `
      <span class="number"></span>
      <div><h3></h3><p></p><span class="status"><span class="dot"></span><span class="text"></span></span></div>
      <div class="step-actions"><button class="toggle"></button><button class="show">Registro</button></div>`;
    row.querySelector(".number").textContent = step.number;
    row.querySelector("h3").textContent = step.name + (step.optional ? " (opcional)" : "");
    row.querySelector("p").textContent = step.description;
    row.querySelector(".toggle").addEventListener("click", () => toggle(step.id));
    row.querySelector(".show").addEventListener("click", () => { selected = step.id; render(); });
    if (step.fields) {
      const box = document.createElement("div");
      box.className = "fields";
      for (const name of step.fields) {
        const label = document.createElement("label");
        const select = FIELDS[name].type === "select";
        const input = document.createElement(select ? "select" : "input");
        input.id = `field-${name}`;
        if (select) for (const [key, text] of Object.entries(data.options[name])) input.add(new Option(text, key));
        else input.type = FIELDS[name].type;
        let value = saved[name] ?? data.values[name];
        if (select && !(value in data.options[name])) value = data.values[name];
        if (input.type === "checkbox") { input.checked = value; label.className = "check"; label.append(input, FIELDS[name].label); }
        else { input.value = value; if (input.type === "number") input.step = "any"; label.append(FIELDS[name].label, input); }
        input.addEventListener("change", () => localStorage.setItem("nicoExterior", JSON.stringify(values())));
        box.append(label);
      }
      row.append(box);
    }
    $("steps").append(row);
  }
}

function values() {
  const result = {};
  for (const [name, field] of Object.entries(FIELDS)) {
    const input = $(`field-${name}`);
    result[name] = field.type === "checkbox" ? input.checked : input.value;
  }
  return result;
}

async function toggle(id) {
  const step = data.steps.find((s) => s.id === id);
  const alive = stateOf(step)[2];
  const form = values();
  if (!alive && step.fields?.some((name) => form[name] === "")) return notice(`Rellena los datos de «${step.name}».`);
  busy.add(id);
  selected = id;
  notice("");
  render();
  try {
    if (alive) await api("/api/stop", { session_id: step.session.id });
    else {
      await api("/api/exterior/start", { step: id, values: form });
      // Each scene has its own starting position.
      const sets = step.sets_by_place?.[form.place] || step.sets;
      for (const [name, value] of Object.entries(sets || {})) $(`field-${name}`).value = value;
      if (sets) localStorage.setItem("nicoExterior", JSON.stringify(values()));
    }
  } catch (error) {
    notice(error.message);
  }
  busy.delete(id);
  await refresh();
}

function render() {
  let live = 0;
  for (const step of data.steps) {
    const [kind, text, alive] = stateOf(step);
    if (kind === "running") live += 1;
    const row = $(`step-${step.id}`);
    row.className = `step ${kind}${selected === step.id ? " selected" : ""}`;
    row.querySelector(".text").textContent = text;
    const button = row.querySelector(".toggle");
    button.textContent = alive ? "Parar" : "Lanzar";
    button.className = `toggle ${alive ? "danger" : "primary"}`;
    button.disabled = busy.has(step.id) || step.session?.status === "stopping" || (!alive && data.checks[step.check] === true);
    button.setAttribute("aria-label", `${button.textContent} ${step.name}`);
    row.querySelector(".show").disabled = !step.session;
  }
  $("summary").textContent = `${live} en marcha · ${data.checks.free_gb} GB de memoria libre`;
  $("stopAll").disabled = !data.steps.some((step) => stateOf(step)[2]);

  const step = data.steps.find((s) => s.id === selected);
  const session = step?.session;
  $("logTitle").textContent = step ? `Registro · ${step.name}` : "Registro";
  $("logCommand").textContent = session ? session.command : "";
  const log = $("log");
  const text = session ? session.logs.map((l) => l.line).join("\n") || "Todavía no ha escrito nada."
    : "Aquí verás lo que escribe la pieza que lances.";
  if (log.textContent !== text) {
    const follow = log.scrollHeight - log.scrollTop - log.clientHeight < 40;
    log.textContent = text;
    if (follow) log.scrollTop = log.scrollHeight;
  }
}

let lost = false;
async function refresh() {
  try {
    data = await api("/api/exterior");
    if (!$("steps").children.length) {
      buildSteps();
      if (!data.checks.gemini_key) notice("Falta GEMINI_API_KEY: la voz arrancará, pero no podrá transcribir. Abre esta página con exterior.sh desde un terminal.");
    }
    if (lost) { lost = false; notice(""); }
    render();
  } catch (error) {
    lost = true;
    notice(`No hay conexión con el lanzador: ${error.message}`);
  }
}

$("stopAll").addEventListener("click", async () => {
  // Nico first, so that nothing keeps moving while the rest closes.
  for (const step of [...data.steps].reverse()) {
    if (stateOf(step)[2]) await api("/api/stop", { session_id: step.session.id }).catch((e) => notice(e.message));
  }
  refresh();
});
$("copyLog").addEventListener("click", () => navigator.clipboard.writeText($("log").textContent));

(async function loop() {
  await refresh();
  setTimeout(loop, 1500);
})();
