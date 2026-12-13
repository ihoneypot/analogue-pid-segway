"use strict";

class Scope {
  constructor() {
    this.samples = [];
    this.specs = [];
    this.selected = new Set(["Angle", "Setpoint", "Output"]);
    this.colors = ["#74e1c1", "#87bbfc", "#f3b283", "#bda2f8", "#e4ce75", "#ef9ebf"];
    this.charts = new Map();
    this.pausedAt = null;
    this.cursor = null;
    this.queued = false;
    this.pan = byId("pan");
    this.range = byId("window");
    this.list = byId("signal-list");

    byId("pause").onclick = () => {
      this.pausedAt = this.pausedAt === null ? this.samples.at(-1)?.t ?? 0 : null;
      text(byId("pause"), this.pausedAt === null ? "Pause" : "Resume");
      this.invalidate();
    };
    const zoom = factor => {
      this.range.value = clamp((Number(this.range.value) || 10) * factor, 1, 60);
      this.invalidate();
    };
    byId("zoom-in").onclick = () => zoom(.5);
    byId("zoom-out").onclick = () => zoom(2);
    this.range.onchange = () => zoom(1);
    this.pan.oninput = () => this.invalidate();
    this.list.closest("details").addEventListener("toggle", () => this.invalidate());
    byId("clear-chart").onclick = () => this.clear();
    const panel = byId("scope-panel");
    const button = byId("fullscreen");
    const fullscreenChanged = () => {
      text(button, document.fullscreenElement || panel.classList.contains("expanded") ?
        "Exit full screen" : "Full screen");
      this.invalidate();
    };
    button.onclick = async () => {
      if (document.fullscreenElement) await document.exitFullscreen();
      else if (panel.classList.contains("expanded")) panel.classList.remove("expanded");
      else if (panel.requestFullscreen) {
        try { await panel.requestFullscreen(); }
        catch { panel.classList.add("expanded"); }
      } else panel.classList.add("expanded");
      fullscreenChanged();
    };
    document.addEventListener("fullscreenchange", fullscreenChanged);
    window.addEventListener("resize", () => this.invalidate());
  }

  setSignals(specs) {
    if (JSON.stringify(specs) === JSON.stringify(this.specs)) return;
    this.specs = specs;
    this.list.replaceChildren();
    const groups = new Map();
    this.rows = specs.map((signal, index) => {
      if (!groups.has(signal.group)) {
        const group = document.createElement("details");
        group.className = "signal-group";
        group.open = signal.group === "IMU" || signal.group === "PID inputs";
        group.addEventListener("toggle", () => this.invalidate());
        const heading = document.createElement("summary");
        heading.textContent = signal.group;
        const table = document.createElement("table");
        table.className = "signal-table";
        const header = table.createTHead().insertRow();
        for (const title of ["Signal", "Source", "Now", "Cursor", "Min", "Max", "Mean"]) {
          const column = document.createElement("th");
          column.scope = "col";
          column.textContent = title;
          header.append(column);
        }
        const body = table.createTBody();
        group.append(heading, table);
        this.list.append(group);
        groups.set(signal.group, {group, body});
      }
      const {group, body} = groups.get(signal.group);
      const row = body.insertRow();
      const label = document.createElement("label");
      const checkbox = document.createElement("input");
      checkbox.type = "checkbox";
      checkbox.checked = this.selected.has(signal.id);
      checkbox.onchange = () => {
        if (checkbox.checked) this.selected.add(signal.id);
        else this.selected.delete(signal.id);
        this.invalidate();
      };
      const name = document.createElement("span");
      name.textContent = signal.label + (signal.unit === "1" ? "" : " (" + signal.unit + ")");
      name.style.setProperty("--signal-color", this.color(index));
      label.append(checkbox, name);
      row.insertCell().append(label);
      return {group, cells: Array.from({length: 6}, () => row.insertCell())};
    });
    this.invalidate();
  }

  color(index) { return this.colors[index % this.colors.length]; }

  push(sample) {
    const previous = this.samples.at(-1);
    if (previous && sample.t < previous.t) this.clear();
    if (previous?.t !== sample.t) this.samples.push(sample);
    if (this.samples.length > 3200) this.samples.splice(0, 200);
    this.invalidate();
  }

  clear() {
    this.samples = [];
    this.cursor = this.pausedAt = null;
    this.pan.value = 0;
    text(byId("pause"), "Pause");
    this.invalidate();
  }

  invalidate() {
    if (this.queued || byId("scope").hidden) return;
    this.queued = true;
    requestAnimationFrame(() => {
      this.queued = false;
      if (!byId("scope").hidden) this.paint();
    });
  }

  paint() {
    const last = this.samples.at(-1);
    const length = (Number(this.range.value) || 10) * 1e6;
    const base = this.pausedAt ?? last?.t ?? 0;
    this.pan.max = Math.max(0, (base - (this.samples[0]?.t ?? base) - length) / 1e6);
    const end = base - Number(this.pan.value) * 1e6;
    const start = end - length;
    const window = this.samples.filter(sample => sample.t >= start && sample.t <= end);
    const cursorTime = start + this.cursor * length;
    const cursor = this.cursor === null ? null : window.reduce((closest, sample) =>
      !closest || Math.abs(sample.t - cursorTime) < Math.abs(closest.t - cursorTime) ? sample : closest, null);
    const traces = new Map();
    const details = this.list.closest("details").open;
    for (const [i, signal] of this.specs.entries()) {
      const {group, cells} = this.rows[i];
      const selected = this.selected.has(signal.id);
      if (!selected && !(details && group.open)) continue;
      let min = Infinity, max = -Infinity, sum = 0, count = 0;
      for (const sample of window) {
        const value = sample.v[i];
        if (!Number.isFinite(value)) continue;
        min = Math.min(min, value);
        max = Math.max(max, value);
        sum += value;
        ++count;
      }
      if (details && group.open) {
        [Number.isFinite(last?.v[i]) ? signal.source : "Unavailable", fmt(last?.v[i]),
          fmt(cursor?.v[i]), fmt(min), fmt(max), fmt(sum / count)].forEach((value, index) => text(cells[index], value));
      }
      if (selected) {
        if (!traces.has(signal.unit)) traces.set(signal.unit, []);
        traces.get(signal.unit).push({i, min, max});
      }
    }
    for (const [unit, chart] of this.charts) chart.node.hidden = !traces.has(unit);
    for (const [unit, series] of traces) {
      if (!this.charts.has(unit)) this.charts.set(unit, this.createChart(unit));
      this.draw(this.charts.get(unit), series, window, start, length);
    }
  }

  createChart(unit) {
    const node = document.createElement("section");
    node.className = "plot";
    const header = document.createElement("header");
    const title = document.createElement("strong");
    title.textContent = unit === "1" ? "Normalised" : unit;
    const scaleInput = name => {
      const input = document.createElement("input");
      input.type = "number";
      input.step = "any";
      input.placeholder = name;
      input.setAttribute("aria-label", name + " (" + unit + ")");
      input.oninput = () => this.invalidate();
      return input;
    };
    const min = scaleInput("Auto min"), max = scaleInput("Auto max");
    const canvas = document.createElement("canvas");
    canvas.setAttribute("aria-label", "Traces in " + title.textContent);
    let drag;
    const move = event => {
      const rect = canvas.getBoundingClientRect();
      const x = event.clientX - rect.left;
      this.cursor = clamp((x - 54) / Math.max(1, rect.width - 64), 0, 1);
      if (drag) {
        this.pan.value = clamp(drag.pan + (event.clientX - drag.x) / rect.width *
          Number(this.range.value), 0, Number(this.pan.max));
      }
      this.invalidate();
    };
    canvas.onpointermove = move;
    canvas.onpointerdown = event => {
      drag = {x: event.clientX, pan: Number(this.pan.value)};
      canvas.setPointerCapture(event.pointerId);
      move(event);
    };
    canvas.onlostpointercapture = () => { drag = null; };
    header.append(title, min, max);
    node.append(header, canvas);
    this.container().append(node);
    return {node, canvas, min, max};
  }

  container() { return byId("charts"); }

  draw(chart, series, samples, start, duration) {
    const {canvas} = chart;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (w < 80 || h < 40) return;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.round(w * ratio), height = Math.round(h * ratio);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, w, h);
    const left = 54, right = w - 10, top = 11, bottom = h - 24;
    let min = Math.min(...series.map(s => s.min)), max = Math.max(...series.map(s => s.max));
    if (!Number.isFinite(min) || !Number.isFinite(max)) [min, max] = [-1, 1];
    const padding = Math.max((max - min) * .07, .005);
    min = chart.min.value === "" ? min - padding : Number(chart.min.value);
    max = chart.max.value === "" ? max + padding : Number(chart.max.value);
    if (max <= min) max = min + 1;
    ctx.font = "11px system-ui";
    ctx.strokeStyle = "#364451";
    ctx.fillStyle = "#a9bac8";
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; ++i) {
      const y = top + (bottom - top) * i / 4;
      ctx.beginPath();
      ctx.moveTo(left, y);
      ctx.lineTo(right, y);
      ctx.stroke();
      ctx.fillText(Number((max - (max - min) * i / 4).toPrecision(4)).toString(), 2, y + 3);
    }
    ctx.fillText("−" + duration / 1e6 + " s", left, h - 6);
    ctx.fillText("0", right - 7, h - 6);
    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, right - left, bottom - top);
    ctx.clip();
    if (this.cursor !== null) {
      const x = left + this.cursor * (right - left);
      ctx.strokeStyle = "#c9d3db";
      ctx.beginPath();
      ctx.moveTo(x, top);
      ctx.lineTo(x, bottom);
      ctx.stroke();
    }
    for (const {i} of series) {
      ctx.strokeStyle = this.color(i);
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      let previous;
      for (const sample of samples) {
        const value = sample.v[i];
        if (!Number.isFinite(value)) { previous = undefined; continue; }
        const x = left + (right - left) * (sample.t - start) / duration;
        const y = bottom - (bottom - top) * (value - min) / (max - min);
        if (previous !== undefined && sample.seq === previous + 1) ctx.lineTo(x, y);
        else ctx.moveTo(x, y);
        previous = sample.seq;
      }
      ctx.stroke();
    }
    ctx.restore();
  }
}

class Recorder {
  constructor(downloadFile) {
    this.downloadFile = downloadFile;
    this.reset();
    byId("record-start").onclick = () => {
      if (!this.config) return;
      this.reset();
      this.recording = true;
      this.setConfig(this.config);
      this.update();
      enableActions();
    };
    byId("record-stop").onclick = () => this.stop("Stopped");
    byId("record-clear").onclick = () => { this.reset(); enableActions(); };
    byId("record-download").onclick = () => this.export();
  }

  reset() {
    this.rows = [];
    this.chunks = [];
    this.specs = [];
    this.count = this.dropped = 0;
    this.last = this.sequence = null;
    this.elapsed = 0;
    this.waiting = false;
    this.recording = false;
    this.reason = "Idle";
    this.update();
  }

  update() {
    const time = this.elapsed / 1e6;
    const status = this.recording ? (this.waiting ? "Recording · waiting for telemetry" : "Recording") : this.reason;
    text(byId("record-status"), status +
      " · " + this.count + " samples · " + time.toFixed(1) + " s · " + this.dropped + " dropped");
    byId("record-stop").disabled = !this.recording;
    byId("record-download").disabled = !this.count;
  }

  add(row) {
    const escaped = row.map(value => {
      const cell = value == null ? "" : String(value);
      return /[",\r\n]/.test(cell) ? '"' + cell.replaceAll('"', '""') + '"' : cell;
    });
    this.rows.push(escaped.join(",") + "\r\n");
    if (this.rows.length === 500) {
      this.chunks.push(this.rows.join(""));
      this.rows = [];
    }
  }

  setConfig(config) {
    const previous = this.config;
    this.config = config;
    if (!this.recording) return;
    if (!this.specs.length) this.specs = config.signals;
    if (config.signals.length !== this.specs.length ||
        config.signals.some((signal, i) => signal.id !== this.specs[i].id || signal.unit !== this.specs[i].unit)) {
      this.stop("Signal layout changed");
      return;
    }
    if (previous && previous.bootId !== config.bootId) {
      this.add(["restart", "", "", config.controller, config.revision, "",
        config.resetReason, this.dropped, "", ...this.specs.map(() => ""), "", ""]);
      this.last = this.sequence = null;
    }
    this.add(["config", this.last, "", config.controller, config.revision, "", "", this.dropped,
      JSON.stringify({version: config.version, bootId: config.bootId, resetReason: config.resetReason, settings: config.settings,
        sources: Object.fromEntries(config.signals.map(signal => [signal.id, signal.source]))}),
      ...this.specs.map(() => ""), "", ""]);
  }

  push(sample) {
    if (!this.recording) return;
    if (this.waiting) {
      this.waiting = false;
      this.update();
    }
    if (sample.seq === this.sequence) return;
    if (this.sequence !== null) {
      const slots = (sample.seq - this.sequence) >>> 0;
      if (sample.t < this.last) return this.stop("ESP32 timestamp moved backwards");
      this.dropped += slots - 1;
      this.elapsed += sample.t - this.last;
    }
    this.sequence = sample.seq;
    this.last = sample.t;
    this.add(["sample", sample.t, sample.seq, this.config.controller, sample.rev, sample.valid,
      sample.fault, this.dropped, "", ...sample.v, sample.state ?? "", sample.armHint ?? ""]);
    if (++this.count >= 30000) this.stop("Memory limit reached");
    else this.update();
  }

  stop(reason) {
    this.recording = false;
    this.reason = reason;
    this.update();
    enableActions();
  }

  interrupted(reason) {
    if (!this.recording || this.waiting) return;
    this.add(["interrupted", this.last, this.sequence, this.config.controller, this.config.revision, "",
      reason, this.dropped, "", ...this.specs.map(() => ""), "", ""]);
    this.waiting = true;
    this.update();
  }

  export() {
    const header = ["event", "esp_timestamp_us", "sequence", "controller", "configuration_revision",
      "input_valid", "fault", "missing_slots", "configuration_json",
      ...this.specs.map(signal => signal.id + "[" + signal.unit + "]"), "operating_state", "arm_hint"].join(",") + "\r\n";
    this.downloadFile("segway-telemetry.csv", ["\ufeff", header, ...this.chunks, this.rows.join("")],
      "text/csv;charset=utf-8");
  }
}
