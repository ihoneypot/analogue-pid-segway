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
  numeric("setpointSlew", "Lean ramp (°/s)", 1, 120, 1),
  numeric("returnSlew", "Return to neutral (°/s)", 1, 120, 1)
];
const sampleFields = [numeric("telemetryHz", "Telemetry rate (Hz)", 5, 50, 1)];
const axes = [[0, "X"], [1, "Y"], [2, "Z"]];
const signs = [[1, "Normal (+1)"], [-1, "Inverted (−1)"]];
const systemFields = [
  ["Control", [
    choice("controller", "PID backend", [[0, "Digital PID"], [1, "Analogue PID"], [2, "Simulation"]]),
    numeric("controlHz", "Control rate (Hz)", 50, 500, 1), ...sampleFields,
    numeric("setpointSlew", "Lean ramp (°/s)", 1, 120, 1),
    numeric("returnSlew", "Return to neutral (°/s)", 1, 120, 1),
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
    numeric("motorRampMs", "Motor compensation ramp (ms)", 1, 120, 1),
    numeric("fallBoostPct", "Falling tilt boost (% of P)", 0, 25, 1),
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
  ["Wheel speed feedback", [
    toggle("speedControl", "Use encoder speed for balancing"),
    choice("forwardPitchSign", "Pitch when leaning forward", [[1, "Positive"], [-1, "Negative"]]),
    numeric("speedGain", "Speed gain (° per m/s)", .1, 20, .1),
    numeric("maxDriveSpeed", "Full joystick speed (m/s)", .01, 1, .01),
    numeric("maxSpeedLean", "Max speed correction (°)", .1, 3, .1)
  ]],
  ["Stationary position hold", [
    toggle("positionHold", "Hold position with speed feedback"),
    numeric("positionGain", "Position gain (1/s)", .1, 4, .1),
    numeric("maxHoldSpeed", "Max return speed (m/s)", .005, .15, .005)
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
