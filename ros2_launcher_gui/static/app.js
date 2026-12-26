const state = {
  config: null,
  sessions: [],
  graph: { nodes: [], topics: [], services: [] },
  tab: "topics",
  mode: localStorage.getItem("ros2GuiMode") || "interior",
  view: localStorage.getItem("ros2GuiView") || "minimal",
  collapsed: JSON.parse(localStorage.getItem("ros2GuiCollapsed") || "{}"),
  busy: {},
};

const $ = (id) => document.getElementById(id);

async function api(path, options = {}) {
  const response = await fetch(path, {
    headers: { "Content-Type": "application/json" },
    ...options,
  });
  const payload = await response.json();
  if (!response.ok || payload.ok === false) {
    throw new Error(payload.error || response.statusText);
  }
  return payload;
}

function statusClass(status) {
  if (status === "running") return "running";
  if (status === "starting" || status === "pending" || status === "stopping") return "starting";
  if (status === "failed") return "failed";
  return "stopped";
}

function statusLabel(status) {
  return {
    running: "levantado",
    starting: "arrancando",
    pending: "pendiente",
    failed: "fallo",
    stopped: "parado",
    stopping: "parando",
  }[status] || status || "desconocido";
}

function escapeHtml(value) {
  return String(value)
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;");
}

function saveCollapsed() {
  localStorage.setItem("ros2GuiCollapsed", JSON.stringify(state.collapsed));
}

function setBusy(key, value) {
  if (value) state.busy[key] = true;
  else delete state.busy[key];
}

async function doAction(key, callback) {
  if (state.busy[key]) return;
  setBusy(key, true);
  renderSessions();
  try {
    await callback();
    await refresh();
  } finally {
    setBusy(key, false);
    renderSessions();
  }
}

function componentsFor(session) {
  return session.components.length ? session.components : [{
    name: session.launcher_name,
    status: session.status,
    pid: session.pid,
    exit_code: session.returncode,
    restartable: true,
  }];
}

function sessionHealth(session) {
  const components = componentsFor(session);
  const failed = components.filter((c) => c.status === "failed").length;
  const running = components.filter((c) => c.status === "running").length;
  const pending = components.filter((c) => c.status === "pending" || c.status === "starting").length;
  const stopped = components.filter((c) => c.status === "stopped").length;
  return { failed, running, pending, stopped, total: components.length };
}

function healthText(health) {
  return `${health.running}/${health.total} levantados · ${health.pending} pendientes · ${health.failed} fallos`;
}

function actionButtons(session, compact = false) {
  const running = session.status === "running" || session.status === "starting" || session.status === "stopping";
  const stopDisabled = !running || state.busy[`stop:${session.id}`];
  const restartDisabled = state.busy[`restart:${session.id}`];
  const removeDisabled = state.busy[`remove:${session.id}`];
  return `
    <div class="session-actions ${compact ? "compact" : ""}">
      <button class="danger" data-stop="${session.id}" ${stopDisabled ? "disabled" : ""}>${state.busy[`stop:${session.id}`] ? "Parando" : "Parar"}</button>
      <button data-restart-session-full="${session.id}" ${restartDisabled ? "disabled" : ""}>${restartDisabled ? "Relanzando" : "Relanzar"}</button>
      <button data-remove="${session.id}" ${removeDisabled ? "disabled" : ""}>Quitar</button>
    </div>
  `;
}

function renderConfig() {
  $("workspace").textContent = state.config.workspace;
  const visibleLaunchers = state.config.launchers.filter((launcher) =>
    !launcher.mode || launcher.mode === "common" || launcher.mode === state.mode
  );
  $("launchers").innerHTML = visibleLaunchers.length ? visibleLaunchers.map((launcher) => `
    <article class="launcher">
      <div class="launcher-meta"><span class="mode-tag ${escapeHtml(launcher.mode || "common")}">${escapeHtml(launcher.mode || "comun")}</span></div>
      <h3>${escapeHtml(launcher.name)}</h3>
      <p>${escapeHtml(launcher.description || "")}</p>
      <code>${escapeHtml(launcher.command)}</code>
      <button class="primary" data-start="${escapeHtml(launcher.id)}">Lanzar</button>
    </article>
  `).join("") : `<article class="launcher empty-launchers"><p>No hay launchers para este entorno.</p></article>`;

  document.querySelectorAll("[data-mode]").forEach((button) => {
    button.classList.toggle("active", button.dataset.mode === state.mode);
  });
  $("modeDescription").textContent = state.mode === "exterior"
    ? "Servicios comunes y navegación GPS, mapas y rutas exteriores."
    : "Servicios comunes y navegación local en mapas interiores.";

  document.querySelectorAll("[data-start]").forEach((button) => {
    button.addEventListener("click", async () => {
      await doAction(`start:${button.dataset.start}`, () => api("/api/start", {
        method: "POST",
        body: JSON.stringify({ launcher_id: button.dataset.start }),
      }));
    });
  });
}

function renderSessions() {
  const running = state.sessions.filter((s) => s.status === "running" || s.status === "starting" || s.status === "stopping").length;
  const failed = state.sessions.filter((s) => s.status === "failed" || s.components.some((c) => c.status === "failed")).length;
  $("summary").innerHTML = `
    <span class="pill">${state.sessions.length} sesiones</span>
    <span class="pill">${running} activas</span>
    <span class="pill">${failed} con fallo</span>
    <span class="pill">${state.graph.topics.length} topics</span>
  `;

  $("sessions").className = `sessions ${state.view}`;
  $("viewMinimal").classList.toggle("active", state.view === "minimal");
  $("viewDetailed").classList.toggle("active", state.view === "detailed");

  if (!state.sessions.length) {
    $("sessions").innerHTML = `<article class="session empty"><p>No hay sesiones en el dashboard.</p></article>`;
    return;
  }

  $("sessions").innerHTML = state.view === "minimal" ? renderMinimalSessions() : renderDetailedSessions();
  bindSessionActions();
}

function renderMinimalSessions() {
  return state.sessions.map((session) => {
    const health = sessionHealth(session);
    const failedClass = health.failed ? "has-failures" : "";
    return `
      <article class="mini-session ${statusClass(session.status)} ${failedClass}">
        <div class="mini-main">
          <span class="dot"></span>
          <div>
            <h3>${escapeHtml(session.launcher_name)}</h3>
            <p>${statusLabel(session.status)} · ${healthText(health)}</p>
          </div>
        </div>
        <code>${escapeHtml(session.command)}</code>
        ${actionButtons(session, true)}
      </article>
    `;
  }).join("");
}

function renderDetailedSessions() {
  return state.sessions.map((session) => {
    const collapsed = Boolean(state.collapsed[session.id]);
    const logsCollapsed = Boolean(state.collapsed[`${session.id}:logs`]);
    const components = componentsFor(session);
    const health = sessionHealth(session);
    return `
      <article class="session ${statusClass(session.status)}">
        <div class="session-head">
          <button class="fold" data-toggle="${session.id}" title="Plegar sesion">${collapsed ? "+" : "-"}</button>
          <div>
            <h3>${escapeHtml(session.launcher_name)}</h3>
            <span class="status ${statusClass(session.status)}"><span class="dot"></span>${statusLabel(session.status)} · pid ${session.pid}</span>
            <span class="health">${healthText(health)}</span>
            <code>${escapeHtml(session.command)}</code>
          </div>
          ${actionButtons(session)}
        </div>
        <div class="session-body ${collapsed ? "hidden" : ""}">
          <div class="components">
            ${components.map((component) => `
              <div class="component ${statusClass(component.status)}">
                <h4>${escapeHtml(component.name)}</h4>
                <span class="status ${statusClass(component.status)}"><span class="dot"></span>${statusLabel(component.status)}${component.pid ? ` · pid ${component.pid}` : ""}${component.exit_code !== null && component.exit_code !== undefined ? ` · exit ${component.exit_code}` : ""}</span>
                <div class="component-actions">
                  ${component.pid && ["running", "starting", "pending", "stopping"].includes(component.status) ? `<button class="danger" data-stop-component-session="${session.id}" data-stop-component="${escapeHtml(component.name)}">${component.status === "stopping" ? "Parando" : "Parar este"}</button>` : ""}
                  ${component.restartable ? `<button data-restart-session="${session.id}" data-restart-component="${escapeHtml(component.name)}">Relanzar solo este</button>` : `<p>No hay comando individual configurado.</p>`}
                </div>
              </div>
            `).join("")}
          </div>
          <div class="log-head">
            <span>Logs</span>
            <button data-toggle="${session.id}:logs">${logsCollapsed ? "Mostrar" : "Ocultar"}</button>
          </div>
          <pre class="logs ${logsCollapsed ? "hidden" : ""}">${escapeHtml(session.logs.map((log) => log.line).join("\n"))}</pre>
        </div>
      </article>
    `;
  }).join("");
}

function bindSessionActions() {
  document.querySelectorAll("[data-toggle]").forEach((button) => {
    button.addEventListener("click", () => {
      const key = button.dataset.toggle;
      state.collapsed[key] = !state.collapsed[key];
      saveCollapsed();
      renderSessions();
    });
  });

  document.querySelectorAll("[data-stop]").forEach((button) => {
    button.addEventListener("click", async () => {
      const id = button.dataset.stop;
      await doAction(`stop:${id}`, () => api("/api/stop", {
        method: "POST",
        body: JSON.stringify({ session_id: id }),
      }));
    });
  });

  document.querySelectorAll("[data-remove]").forEach((button) => {
    button.addEventListener("click", async () => {
      const id = button.dataset.remove;
      await doAction(`remove:${id}`, () => api("/api/remove", {
        method: "POST",
        body: JSON.stringify({ session_id: id }),
      }));
    });
  });

  document.querySelectorAll("[data-restart-session-full]").forEach((button) => {
    button.addEventListener("click", async () => {
      const id = button.dataset.restartSessionFull;
      await doAction(`restart:${id}`, () => api("/api/restart-session", {
        method: "POST",
        body: JSON.stringify({ session_id: id }),
      }));
    });
  });

  document.querySelectorAll("[data-stop-component-session]").forEach((button) => {
    button.addEventListener("click", async () => {
      await doAction(`stop-component:${button.dataset.stopComponentSession}:${button.dataset.stopComponent}`, () => api("/api/stop-component", {
        method: "POST",
        body: JSON.stringify({
          session_id: button.dataset.stopComponentSession,
          component: button.dataset.stopComponent,
        }),
      }));
    });
  });

  document.querySelectorAll("[data-restart-session]").forEach((button) => {
    button.addEventListener("click", async () => {
      await doAction(`restart-component:${button.dataset.restartSession}:${button.dataset.restartComponent}`, () => api("/api/restart-component", {
        method: "POST",
        body: JSON.stringify({
          session_id: button.dataset.restartSession,
          component: button.dataset.restartComponent,
        }),
      }));
    });
  });
}

function renderGraph() {
  const error = $("graphError");
  if (state.graph.error) {
    error.textContent = state.graph.error;
    error.classList.remove("hidden");
  } else {
    error.classList.add("hidden");
  }

  const items = state.graph[state.tab] || [];
  $("graphList").innerHTML = items.length ? items.map((item) => {
    const topic = state.tab === "topics" ? item.split(" ")[0] : "";
    return `<button class="graph-item" ${topic ? `data-topic="${escapeHtml(topic)}"` : ""}>${escapeHtml(item)}</button>`;
  }).join("") : `<p>No hay datos para mostrar.</p>`;

  document.querySelectorAll("[data-topic]").forEach((button) => {
    button.addEventListener("click", () => showTopic(button.dataset.topic));
  });
}

async function subscribeTopic(topic, mode) {
  await api("/api/subscribe-topic", {
    method: "POST",
    body: JSON.stringify({ topic, mode }),
  });
  $("topicDialog").close();
  await refresh();
}

async function showTopic(topic) {
  $("topicTitle").textContent = topic;
  $("topicInfo").textContent = "Cargando...";
  $("topicDialog").dataset.topic = topic;
  $("topicDialog").showModal();
  try {
    const payload = await api(`/api/topic-info?topic=${encodeURIComponent(topic)}`);
    $("topicInfo").textContent = payload.output || "Sin salida.";
  } catch (error) {
    $("topicInfo").textContent = error.message;
  }
}

async function refresh() {
  const payload = await api("/api/state");
  state.sessions = payload.sessions;
  state.graph = payload.graph;
  renderSessions();
  renderGraph();
}

async function loadConfig() {
  const payload = await api("/api/config");
  state.config = payload.config;
  renderConfig();
}

async function init() {
  await loadConfig();
  await refresh();
  setInterval(refresh, 2500);

  $("viewMinimal").addEventListener("click", () => {
    state.view = "minimal";
    localStorage.setItem("ros2GuiView", state.view);
    renderSessions();
  });

  $("viewDetailed").addEventListener("click", () => {
    state.view = "detailed";
    localStorage.setItem("ros2GuiView", state.view);
    renderSessions();
  });

  $("reloadConfig").addEventListener("click", async () => {
    const payload = await api("/api/reload-config", { method: "POST", body: "{}" });
    state.config = payload.config;
    renderConfig();
  });

  document.querySelectorAll("[data-mode]").forEach((button) => {
    button.addEventListener("click", () => {
      state.mode = button.dataset.mode;
      localStorage.setItem("ros2GuiMode", state.mode);
      renderConfig();
    });
  });

  $("runCustom").addEventListener("click", async () => {
    const name = $("customName").value.trim() || "Comando custom";
    const command = $("customCommand").value.trim();
    if (!command) return;
    await doAction("custom:start", () => api("/api/start", {
      method: "POST",
      body: JSON.stringify({ name, command }),
    }));
  });

  $("saveCustom").addEventListener("click", async () => {
    const name = $("customName").value.trim();
    const command = $("customCommand").value.trim();
    if (!name || !command) return;
    const payload = await api("/api/launchers", {
      method: "POST",
      body: JSON.stringify({ name, command }),
    });
    state.config.launchers.push(payload.launcher);
    renderConfig();
  });

  document.querySelectorAll(".tab").forEach((tab) => {
    tab.addEventListener("click", () => {
      document.querySelectorAll(".tab").forEach((item) => item.classList.remove("active"));
      tab.classList.add("active");
      state.tab = tab.dataset.tab;
      renderGraph();
    });
  });

  document.querySelectorAll("[data-topic-mode]").forEach((button) => {
    button.addEventListener("click", () => subscribeTopic($("topicDialog").dataset.topic, button.dataset.topicMode));
  });

  $("closeTopic").addEventListener("click", () => $("topicDialog").close());
}

init().catch((error) => {
  document.body.innerHTML = `<main><h1>Error arrancando GUI</h1><pre>${escapeHtml(error.stack || error.message)}</pre></main>`;
});
