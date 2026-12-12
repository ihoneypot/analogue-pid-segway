"use strict";

const byId = id => document.getElementById(id);
const all = selector => Array.from(document.querySelectorAll(selector));
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
const fmt = (value, digits = 2) => Number.isFinite(value) ? value.toFixed(digits) : "—";
const text = (node, value) => { if (node.textContent !== value) node.textContent = value; };
const numeric = (key, label, min, max, step, extra = {}) => ({key, label, min, max, step, ...extra});
const toggle = (key, label) => ({key, label, toggle: true});
const choice = (key, label, options) => ({key, label, options});

const pidFields = [
  numeric("kp", "Kp", 0, 5, .001, {slider: .25, cap: 1}),
  numeric("ki", "Ki", 0, 5, .001, {slider: .5, cap: 1}),
  numeric("kd", "Kd", 0, 5, .0001, {slider: .05, cap: 1}),
  numeric("trim", "Neutral balancing angle (°)", -8, 8, .1),
  numeric("integralLimit", "Integral limit", 0, 1, .01, {cap: 8}),
  numeric("outputLimit", "Max balancing correction", .01, 1, .01),
  numeric("derivativeHz", "Derivative cutoff (Hz, 0 bypasses)", 0, 100, 1, {cap: 16}),
  numeric("deadband", "Error deadband (°)", 0, 5, .05, {cap: 1}),
  {...toggle("p", "Enable P"), cap: 64}, {...toggle("i", "Enable I"), cap: 64},
  {...toggle("d", "Enable D"), cap: 64},
  {...toggle("derivativeOnMeasurement", "Derivative on measurement"), cap: 16}
];
const motionFields = [
  numeric("trim", "Neutral balancing angle (°)", -8, 8, .1),
  numeric("driveAngle", "Max driving inclination (°)", 0, 10, .1),
  numeric("steering", "Max steering (normalised)", 0, .5, .01),
  numeric("setpointSlew", "Acceleration ramp (°/s)", 1, 120, 1),
  numeric("returnSlew", "Deceleration ramp (°/s)", 1, 120, 1)
];
const sampleFields = [numeric("telemetryHz", "Telemetry rate (Hz)", 5, 50, 1)];
const axes = [[0, "X"], [1, "Y"], [2, "Z"]];
const signs = [[1, "Normal (+1)"], [-1, "Inverted (−1)"]];
const systemFields = [
  ["Control", [
    choice("controller", "PID backend", [[0, "Digital PID"], [1, "Analogue PID"], [2, "Simulation"]]),
    numeric("controlHz", "Control rate (Hz)", 50, 500, 1), ...sampleFields,
    numeric("setpointSlew", "Acceleration ramp (°/s)", 1, 120, 1),
    numeric("returnSlew", "Deceleration ramp (°/s)", 1, 120, 1),
    choice("balanceSign", "Balance output polarity", signs)
  ]],
  ["IMU orientation and fusion", [
    choice("tiltAxis", "Tilt accelerometer axis", axes), choice("tiltSign", "Tilt axis sign", signs),
    choice("upAxis", "Up accelerometer axis", axes), choice("upSign", "Up axis sign", signs),
    choice("gyroAxis", "Pitch gyroscope axis", axes), choice("gyroSign", "Gyroscope sign", signs),
    numeric("filterSeconds", "Complementary filter time constant (s)", .01, 2, .01),
    numeric("zeroAngle", "Upright zero (°)", -180, 180, .1),
    ...["X", "Y", "Z"].map(axis => numeric("gyroBias" + axis, "Gyro " + axis + " bias (°/s)", -40, 40, .01)),
    ...["X", "Y", "Z"].map(axis => numeric("accelBias" + axis, "Accel " + axis + " bias (g)", -.5, .5, .001))
  ]],
  ["Motor driver", [
    numeric("pwmHz", "PWM frequency (Hz)", 500, 12000, 100),
    ...["left", "right"].flatMap(side => [
      numeric(side + "Comp", side + " compensation", .25, 2, .01),
      numeric(side + "Min", side + " min duty", 0, .5, .01),
      numeric(side + "Max", side + " max duty", .05, 1, .01),
      toggle(side + "Invert", "Invert " + side + " motor")
    ])
  ]],
  ["Wheel encoders", [
    toggle("encoderEnabled", "Read wheel encoders"),
    numeric("encoderLeftCountsPerRev", "Left counts per wheel turn", 0, 1000000, 1),
    numeric("encoderRightCountsPerRev", "Right counts per wheel turn", 0, 1000000, 1),
    numeric("wheelDiameterMm", "Wheel diameter (mm)", 0, 1000, .1),
    toggle("encoderInvertLeft", "Invert left encoder count"),
    toggle("encoderInvertRight", "Invert right encoder count")
  ]],
  ["Safety", [
    toggle("autoBalance", "Automatic activation from standby"),
    numeric("armAngle", "Activation angle ± (° from neutral)", 1, 15, .1),
    numeric("armConfirmMs", "Activation confirmation (ms)", 100, 10000, 50),
    numeric("recoveryAngle", "Recovery angle (°) · exits manual mode", 1, 45, .1),
    numeric("fallAngle", "Fall tilt (°)", 5, 45, .1),
    numeric("commandTimeoutMs", "Driving timeout (ms)", 150, 1500, 10),
    numeric("watchdogPeriods", "Control timeout (periods)", 2, 10, 1),
    numeric("lowBatteryV", "Low-battery cutoff (V, 0 disables)", 0, 18, .1)
  ]]
];
const simulationFields = [
  choice("waveform", "Inclination input", [[0, "Sine"], [1, "Square"], [2, "Triangle"], [3, "Step"], [4, "Pendulum plant"]]),
  numeric("amplitude", "Amplitude (°)", 0, 30, .1),
  numeric("waveHz", "Frequency (Hz)", .05, 10, .05),
  numeric("waveOffset", "Offset (°)", -20, 20, .1),
  numeric("noise", "Noise amplitude (°)", 0, 8, .1),
  numeric("disturbance", "Disturbance (°)", -30, 30, .1)
];

let socket, config, latest, client = 0, nextId = 0, requestId = 0, requestTimer, requestForm;
let display = "drive", connected = false, telemetryDelayed = false, lastTelemetry = 0;
let indexes = new Map();

function download(name, parts, type) {
  const url = URL.createObjectURL(new Blob(parts, {type}));
  const link = document.createElement("a");
  link.href = url;
  link.download = name;
  document.body.append(link);
  link.click();
  link.remove();
  setTimeout(() => URL.revokeObjectURL(url), 30000);
}

const plot = new Scope();
const log = new Recorder(download);

function send(payload) {
  if (socket?.readyState !== WebSocket.OPEN) return false;
  socket.send(JSON.stringify(payload));
  return true;
}

function enableActions() {
  const ready = connected && !telemetryDelayed && !!config && !!latest;
  const sim = config?.settings.controller === 2;
  const owns = manualDriving();
  const armed = ready && latest.armed;
  const faulted = ready && ["FALLEN", "FAULT", "EMERGENCY_STOP"].includes(latest.state);
  const armButton = byId("arm-balance");
  armButton.dataset.action = faulted ? "rearm" : "arm";
  text(armButton, faulted ? "Rearm controller" : "Arm balance");
  let driveHelp = "Manual driving becomes available after the robot is balancing.";
  if (faulted) driveHelp = latest.canRearm ? "Press Rearm controller, then hold the chassis upright." :
    "Restore valid sensor readings and clear the fault to rearm.";
  else if (ready && requestId && !armed) driveHelp = "Waiting for the ESP32 to confirm the last command.";
  else if (ready && latest.calibrating) driveHelp = "Hold the chassis still while the IMU calibrates.";
  else if (ready && latest.state === "WAITING_UPRIGHT") {
    driveHelp = latest.armHint || (latest.canArm && !latest.autoPending ? "Press Arm balance to start." :
      "Hold the chassis upright and still.");
  }
  else if (owns) driveHelp = "Joystick enabled. Center it to return to neutral.";
  else if (ready && latest.owner) driveHelp = "Another browser has manual driving control.";
  else if (ready && latest.canDrive) driveHelp = "Press Enable manual driving to unlock the joystick.";
  else if (armed) driveHelp = "Manual driving becomes available inside the recovery angle.";
  text(byId("drive-help"), driveHelp);
  for (const button of all("[data-action]")) {
    const action = button.dataset.action;
    const stop = action === "estop" || action === "stop";
    let enable = stop ? connected : ready && !requestId;
    if (ready) {
      if (["arm", "rearm", "save", "load", "defaults", "configure", "zero", "calibrate", "captureNeutral"].includes(action)) {
        enable &&= !armed && !latest.calibrating;
      }
      if (["calibrate", "zero", "captureNeutral"].includes(action)) enable &&= !sim && latest.valid;
      if (action === "arm") enable &&= latest.canArm === true;
      if (action === "rearm") enable &&= latest.canRearm === true;
      if (action === "enableDrive") enable &&= latest.canDrive === true;
      if (action === "disableDrive") enable &&= owns;
      if (action === "autoBalance") enable &&= !sim;
      if (["reset", "resetIntegral", "tune"].includes(action)) enable &&= !latest.owner || owns;
      if (action === "resetIntegral") enable &&= !!(config.pidCaps & 4);
      if (action === "disturb" || action === "restartWave") enable &&= sim;
    }
    button.disabled = !enable;
  }
  byId("download-settings").disabled = !config;
  byId("record-start").disabled = !ready || log.recording;
  byId("joystick").classList.toggle("ready", owns && display === "drive");
  byId("joystick").setAttribute("aria-disabled", String(!owns));
  byId("joystick").tabIndex = owns ? 0 : -1;
  if (!owns) releaseInput(false);
}

function addField(parent, spec, values, enabled, previous) {
  const label = document.createElement("label");
  label.className = "field" + (spec.toggle ? " checkbox" : "");
  const title = document.createElement("span");
  title.textContent = spec.label + (enabled ? "" : " · unavailable");
  const input = document.createElement(spec.options ? "select" : "input");
  input.name = spec.key;
  input.disabled = !enabled;
  const value = previous?.get(spec.key) ?? values[spec.key];
  label.append(title, input);
  if (spec.options) {
    for (const [id, name] of spec.options) {
      const option = new Option(name, id);
      if (spec.key === "controller" && id === 1 && !config.analogAvailable) {
        option.text += " · hardware absent";
        option.disabled = true;
      }
      input.append(option);
    }
    input.value = value;
  } else if (spec.toggle) {
    input.type = "checkbox";
    input.checked = value;
  } else {
    input.type = "number";
    input.min = spec.min;
    input.max = spec.max;
    input.step = spec.step >= 1 ? "1" : "any";
    input.required = true;
    input.value = typeof value === "number" ? Number(value.toPrecision(7)) : value;
  }
  if (spec.slider) {
    const range = document.createElement("input");
    range.type = "range";
    range.min = spec.min;
    range.max = Math.max(spec.slider, Number(input.value));
    range.step = spec.step;
    range.value = input.value;
    range.disabled = !enabled;
    range.setAttribute("aria-label", spec.label + " slider");
    range.addEventListener("input", () => {
      input.value = range.value;
      input.dataset.dirty = "1";
    });
    input.addEventListener("input", () => {
      range.max = Math.max(spec.slider, Number(input.value));
      range.value = input.value;
    });
    label.append(range);
  }
  if (previous?.has(spec.key)) input.dataset.dirty = "1";
  input.addEventListener("input", () => { input.dataset.dirty = "1"; });
  parent.append(label);
}

function buildForm(id, groups, values, available = () => true, preserve = true) {
  const form = byId(id);
  const old = new Map();
  if (preserve) {
    for (const input of form.querySelectorAll("[data-dirty]")) {
      old.set(input.name, input.type === "checkbox" ? input.checked : input.value);
    }
  }
  form.replaceChildren();
  for (const [title, specs] of groups) {
    let container = form;
    if (title) {
      const group = document.createElement("fieldset");
      const legend = document.createElement("legend");
      legend.textContent = title;
      container = document.createElement("div");
      container.className = "form-grid";
      group.append(legend, container);
      form.append(group);
    }
    for (const spec of specs) addField(container, spec, values, available(spec), old);
  }
}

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
  const ws = new WebSocket("ws://" + location.host + "/ws?compact=1&paced=1");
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
    } else if (frame.type === "config") applySchema(frame);
    else if (frame.type === "telemetry" && connected && frame.rev === config?.revision) {
      displayFrame(frame);
      send({type: "telemetryAck", seq: frame.seq});
    }
    else if (frame.type === "ack") {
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
  if (age > 4000) {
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
