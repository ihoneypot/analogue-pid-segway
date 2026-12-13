"use strict";

const plot = new Scope();
const log = new Recorder(download);

function applySchema(schema) {
  if (config && config.bootId === schema.bootId && config.revision === schema.revision) return;
  if (schema.groups && schema.sources) {
    const signals = schema.signals.map(([id, label, unit, group, source]) => ({
      id, label, unit, group: schema.groups[group], source: schema.sources[source]
    }));
    schema = {...schema, signals};
  }
  const modeChanged = config?.settings.controller !== schema.settings.controller;
  if (config && config.bootId !== schema.bootId) {
    plot.clear();
    text(byId("restart-status"), "ESP32 restarted · " + schema.resetReason);
  }
  config = schema;
  indexes = new Map(config.signals.map((signal, index) => [signal.id, index]));
  plot.setSignals(config.signals);
  log.setConfig(config);
  const settings = config.settings;
  const auto = byId("auto-balance");
  auto.setAttribute("aria-pressed", String(settings.autoBalance));
  text(auto, "Automatic self-balancing · " + (settings.autoBalance ? "ON" : "OFF"));
  const profile = ["digital", "analog", "simulation"][settings.controller];
  const sim = settings.controller === 2;
  const analog = settings.controller === 1;
  buildForm("pid-form", [["", pidFields]], {...settings[profile], trim: settings.trim},
    spec => !spec.cap || !!(config.pidCaps & spec.cap), !modeChanged);
  buildForm("motion-form", [["", motionFields]], settings);
  buildForm("sample-form", [["", sampleFields]], settings);
  buildForm("system-form", systemFields, settings, spec => {
    if (spec.key === "lowBatteryV") return config.batteryAvailable && !sim;
    if (spec.key === "motorRampMs") return config.motor === "L298N";
    if (spec.key === "fallBoostPct") return !analog && !sim;
    if (/^(left|right|pwm)/.test(spec.key)) return !!(config.motorCaps & 2);
    return true;
  }, !modeChanged);
  buildForm("simulation-form", [["", simulationFields]], settings, () => sim, !modeChanged);
  byId("simulation-card").hidden = !sim;
  byId("battery-reading").hidden = !config.batteryAvailable || sim;
  for (const reading of all("[data-wheel-reading]")) reading.hidden = !settings.encoderEnabled || sim;
  text(byId("pid-name"), config.controller);
  text(byId("active-controller"), config.controller);
  text(byId("active-motor"), config.motor);
  text(byId("firmware"), "Firmware " + config.version);
  text(byId("reset-reason"), config.resetReason);
  const pidFeatures = [[1, "adjustable gains"], [2, "branch telemetry"], [4, "integral reset"],
    [8, "anti-windup"], [16, "derivative filtering"], [32, "saturation reporting"],
    [64, "branch switching"], [128, "hardware calibration"]];
  text(byId("pid-capabilities"), "Supports " +
    (pidFeatures.filter(([bit]) => config.pidCaps & bit).map(([, name]) => name).join(", ") || "no adjustable features"));
  const motorFeatures = [[1, "brake"], [2, "adjustable PWM"], [4, "current sensing"],
    [8, "fault input"], [16, "hardware dead time"], [32, "temperature sensing"]];
  const caps = motorFeatures.filter(([bit]) => config.motorCaps & bit).map(([, name]) => name);
  text(byId("motor-capabilities"), config.motor + (caps.length ? " · " + caps.join(", ") : ""));
  text(byId("analogue-status"), analog ? "Converter and circuit telemetry" :
    config.analogAvailable ? "Select Analogue PID in System to view hardware telemetry." :
      "Analogue electronics are unavailable in this build.");
  const analogReadings = byId("analogue-readings");
  analogReadings.replaceChildren();
  if (analog) {
    for (const id of ["Dac0", "Dac1", "Adc", "WiperP", "WiperI", "WiperD", "AnalogNorm"]) {
      const signal = config.signals[indexes.get(id)];
      const group = document.createElement("div");
      const term = document.createElement("dt");
      const value = document.createElement("dd");
      term.textContent = signal.label;
      value.dataset.reading = id;
      value.dataset.unit = signal.unit;
      group.append(term, value);
      analogReadings.append(group);
    }
  }
  enableActions();
}

function displayFrame(frame) {
  lastTelemetry = performance.now();
  const resume = !latest || telemetryDelayed;
  telemetryDelayed = false;
  latest = frame;
  if (resume) displayConnection();
  const sim = config.settings.controller === 2;
  const labels = {
    INITIALISING: "Initialising",
    CALIBRATING: "Calibrating IMU",
    WAITING_UPRIGHT: frame.autoPending ? "Waiting for upright position · automatic start" :
      frame.canArm ? "Standby · ready to arm" : "Waiting for upright position",
    BALANCING: "Autonomous self-balancing active",
    DRIVING: frame.owner === client ? "Manual driving active" : "Manual driving · another browser",
    FALLEN: "Fallen · rearm required",
    FAULT: "Fault · rearm required",
    EMERGENCY_STOP: "Emergency stop · rearm required"
  };
  const state = (sim ? "Simulation · " : "") + (labels[frame.state] ?? (frame.armed ? "Balancing" : "Disarmed"));
  text(byId("balance-state"), state);
  text(byId("fault"), frame.fault);
  text(byId("calibration-status"), frame.calibrationMessage ?? "");
  for (const node of all("[data-reading]")) {
    const value = frame.v[indexes.get(node.dataset.reading)];
    if (node.dataset.reading === "Saturated") {
      text(node, Number.isFinite(value) ? (value ? "Yes" : "No") : "—");
      continue;
    }
    text(node, Number.isFinite(value) ? fmt(value * Number(node.dataset.scale ?? 1), Number(node.dataset.decimals ?? 2)) +
      (node.dataset.unit ? " " + node.dataset.unit : "") : "—");
  }
  plot.push(frame);
  log.push(frame);
  enableActions();
}

function displayConnection() {
  const live = connected && !!latest && !telemetryDelayed;
  text(byId("connection"), live ? "Connected" : !connected ? "Reconnecting" :
    telemetryDelayed ? "Telemetry delayed" : "Waiting for telemetry");
  byId("connection").classList.toggle("online", live);
}

function online(state) {
  connected = state;
  if (!state) {
    client = 0;
    latest = null;
    requestId = 0;
    requestForm = null;
    clearTimeout(requestTimer);
    log.interrupted("WebSocket disconnected");
    text(byId("balance-state"), "Readings paused · reconnecting");
  }
  displayConnection();
  enableActions();
}

function reconnect(ws) {
  if (socket !== ws) return;
  socket = null;
  online(false);
  setTimeout(connect, 1000);
}

function connect() {
  const ws = new WebSocket("ws://" + location.host + "/ws?compact=1");
  let nextConfigRequest = 0;
  socket = ws;
  lastTelemetry = performance.now();
  telemetryDelayed = false;
  ws.addEventListener("open", () => {
    if (socket !== ws) return;
    lastTelemetry = performance.now();
  });
  ws.addEventListener("close", () => reconnect(ws));
  ws.addEventListener("error", () => ws.close());
  ws.addEventListener("message", event => {
    if (socket !== ws) return;
    const frame = JSON.parse(event.data);
    if (frame.type === "hello") {
      client = frame.client;
      online(true);
    } else if (frame.type === "config") {
      applySchema(frame);
      nextConfigRequest = 0;
    } else if (frame.type === "telemetry") {
      if (!connected) return;
      if (frame.rev !== config?.revision) {
        const now = performance.now();
        if (now >= nextConfigRequest) {
          send({type: "configRequest"});
          nextConfigRequest = now + 500;
        }
        return;
      }
      displayFrame(frame);
    } else if (frame.type === "ack") {
      if (frame.id === requestId) {
        if (frame.ok && requestForm) {
          for (const node of requestForm.querySelectorAll("[data-dirty]")) delete node.dataset.dirty;
        }
        requestId = 0;
        requestForm = null;
        clearTimeout(requestTimer);
        enableActions();
      }
      text(byId("message"), frame.message);
    }
  });
}

function command(button) {
  if (button.disabled) return;
  const action = button.dataset.action;
  const id = ++nextId;
  const payload = {type: action, id};
  if (action === "autoBalance") payload.values = {autoBalance: !config.settings.autoBalance};
  const form = button.dataset.form && byId(button.dataset.form);
  if (form) {
    if (!form.reportValidity()) return;
    if (form.id === "system-form") {
      const field = name => form.elements.namedItem(name);
      const speed = field("speedControl").checked;
      if (field("positionHold").checked && !speed) {
        text(byId("message"), "Enable wheel speed feedback before position hold.");
        return;
      }
      if (speed && (!field("encoderEnabled").checked ||
          ["encoderLeftCountsPerRev", "encoderRightCountsPerRev", "wheelDiameterMm"]
            .some(name => Number(field(name).value) <= 0))) {
        text(byId("message"), "Speed feedback needs both encoder scales and the wheel diameter. Enable wheel encoders first.");
        return;
      }
    }
    payload.values = {};
    for (const input of form.querySelectorAll("[data-dirty]")) {
      if (input.disabled) continue;
      payload.values[input.name] = input.type === "checkbox" ? input.checked : Number(input.value);
    }
    if (!Object.keys(payload.values).length) {
      text(byId("message"), "No changes to apply");
      return;
    }
  }
  if (action === "estop" || action === "stop" || action === "disableDrive") releaseInput(true);
  if (!send(payload) || action === "estop" || action === "stop") return;
  requestId = id;
  requestForm = form;
  text(byId("message"), "");
  enableActions();
  requestTimer = setTimeout(() => {
    requestId = 0;
    requestForm = null;
    text(byId("message"), "The ESP32 did not acknowledge the command");
    enableActions();
  }, 3500);
}

const stick = byId("joystick");
let pointer = null, turn = 0, forward = 0;
const keys = new Set();
const arrows = ["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown"];

function manualDriving() {
  return connected && !telemetryDelayed && latest?.state === "DRIVING" && latest.owner === client;
}
function driveAllowed() {
  return display === "drive" && manualDriving();
}
function stickPosition(x, y) {
  const length = Math.max(1, Math.hypot(x, y));
  turn = x / length;
  forward = y / length;
  const radius = stick.clientWidth * .34;
  stick.style.setProperty("--x", turn * radius + "px");
  stick.style.setProperty("--y", -forward * radius + "px");
  if (driveAllowed()) send({type: "drive", turn, forward});
}
function releaseInput(notify = true) {
  const moving = pointer !== null || keys.size || turn || forward;
  if (!moving) return;
  const oldPointer = pointer;
  pointer = null;
  if (oldPointer !== null && stick.hasPointerCapture(oldPointer)) stick.releasePointerCapture(oldPointer);
  keys.clear();
  if (notify) stickPosition(0, 0);
  else {
    turn = forward = 0;
    stick.style.setProperty("--x", "0px");
    stick.style.setProperty("--y", "0px");
  }
}
function pointerPosition(event) {
  const box = stick.getBoundingClientRect();
  const scale = box.width * .36;
  stickPosition((event.clientX - box.left - box.width / 2) / scale,
    (box.top + box.height / 2 - event.clientY) / scale);
}
stick.addEventListener("pointerdown", event => {
  if (!driveAllowed() || pointer !== null) return;
  keys.clear();
  pointer = event.pointerId;
  stick.setPointerCapture(pointer);
  pointerPosition(event);
});
stick.addEventListener("pointermove", event => {
  if (event.pointerId === pointer) pointerPosition(event);
});
for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
  stick.addEventListener(name, event => { if (event.pointerId === pointer) releaseInput(); });
}
function keyPosition() {
  stickPosition(Number(keys.has("ArrowRight")) - Number(keys.has("ArrowLeft")),
    Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown")));
}
stick.addEventListener("keydown", event => {
  if (!driveAllowed() || pointer !== null || !arrows.includes(event.key)) return;
  event.preventDefault();
  keys.add(event.key);
  keyPosition();
});
stick.addEventListener("keyup", event => {
  if (!keys.delete(event.key)) return;
  event.preventDefault();
  keyPosition();
});
stick.addEventListener("blur", () => { if (keys.size) releaseInput(); });
window.addEventListener("blur", () => releaseInput());
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseInput(); });

for (const tab of all("[data-view]")) {
  tab.addEventListener("click", () => {
    releaseInput();
    display = tab.dataset.view;
    for (const panel of all(".view")) panel.hidden = panel.id !== display;
    for (const item of all("[data-view]")) item.removeAttribute("aria-current");
    tab.setAttribute("aria-current", "page");
    enableActions();
    plot.invalidate();
  });
}
for (const button of all("[data-action]")) button.addEventListener("click", () => command(button));
for (const form of all("form")) form.addEventListener("submit", event => event.preventDefault());
byId("download-settings").onclick = () => download("segway-config.json",
  [JSON.stringify({firmware: config.version, revision: config.revision, ...config.settings}, null, 2)], "application/json");

setInterval(() => {
  if (!socket) return;
  const age = performance.now() - lastTelemetry;
  // Allow the HTTP upgrade its own deadline. Once open, detect stale readings promptly.
  const timeout = socket.readyState === WebSocket.CONNECTING ? 10000 : 4000;
  if (age > timeout) {
    const ws = socket;
    reconnect(ws);
    ws.close();
    return;
  }
  if (socket.readyState !== WebSocket.OPEN) return;
  if (age > 1000 && !telemetryDelayed) {
    telemetryDelayed = true;
    log.interrupted("Telemetry stalled");
    text(byId("balance-state"), "Readings paused · telemetry delayed");
    displayConnection();
    enableActions();
  }
  if (manualDriving() && !document.hidden) send({type: "drive", turn, forward});
}, 85);
connect();
