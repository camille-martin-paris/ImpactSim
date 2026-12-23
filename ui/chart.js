// SPDX-License-Identifier: Apache-2.0
// A line chart over time: one axis, a cursor at the instant shown, a readout under the pointer. Drawn on a canvas, in the
// colours of the page.
export class LineChart {
  constructor(canvas, series, options) {
    this.canvas = canvas;
    this.series = series;
    this.options = options;
    this.lines = [];
    this.duration = 1;
    this.time = 0;
    this.hover = null;
    canvas.addEventListener("pointermove", event => { this.hover = this.secondsAt(event); this.draw(); this.tooltip(event); });
    canvas.addEventListener("pointerleave", () => { this.hover = null; this.options.tooltip.hidden = true; this.draw(); });
    canvas.addEventListener("pointerdown", event => this.options.seek(this.secondsAt(event)));
  }

  data(results, duration) {
    this.lines = this.series.map(s => { const [values, period] = s.values(results); return { values: values || [], period }; });
    this.duration = duration;
    this.draw();
  }
  cursor(time) {
    if (time === this.time) return;
    this.time = time;
    this.draw();
  }

  get plot() { return { left: 34, right: this.canvas.clientWidth - 6, top: 8, bottom: this.canvas.clientHeight - 18 }; }
  secondsAt(event) {
    const box = this.canvas.getBoundingClientRect(), p = this.plot;
    return Math.max(0, Math.min(1, (event.clientX - box.left - p.left) / (p.right - p.left))) * this.duration;
  }
  valueAt(line, seconds) {
    if (!line.values.length) return null;
    const position = seconds / line.period;
    if (position > line.values.length - 1) return null;
    const i = Math.floor(position), f = position - i;
    return line.values[i] + ((line.values[i + 1] ?? line.values[i]) - line.values[i]) * f;
  }

  tooltip(event) {
    const tip = this.options.tooltip, rows = [`${this.options.format(this.hover * 1000, 1)} ms`];
    for (const [i, line] of this.lines.entries()) {
      const value = this.valueAt(line, this.hover);
      if (value !== null) rows.push(`${this.series.length > 1 ? this.series[i].name + "  " : ""}${this.options.format(value, Math.abs(value) < 10 ? 2 : 1)} ${this.options.unit}`);
    }
    tip.textContent = rows.join("\n");
    tip.hidden = false;
    tip.style.left = `${Math.min(innerWidth - tip.offsetWidth - 8, event.clientX + 14)}px`;
    tip.style.top = `${Math.max(8, event.clientY - tip.offsetHeight - 10)}px`;
  }

  draw() {
    const canvas = this.canvas, w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const ratio = Math.min(devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) { canvas.width = Math.round(w * ratio); canvas.height = Math.round(h * ratio); }
    const g = canvas.getContext("2d"), style = getComputedStyle(document.documentElement), colour = name => style.getPropertyValue(name).trim();
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    g.clearRect(0, 0, w, h);
    const p = this.plot;
    let low = 0, high = 0;
    for (const line of this.lines) for (const v of line.values) { if (v < low) low = v; if (v > high) high = v; }
    if (high - low < 1e-9) high = low + 1;
    // Round steps, three or four of them.
    const rough = (high - low) / 3, magnitude = 10 ** Math.floor(Math.log10(rough)), step = [1, 2, 2.5, 5, 10].find(m => m * magnitude >= rough) * magnitude;
    low = Math.floor(low / step) * step;
    high = Math.ceil(high / step) * step;
    const x = seconds => p.left + seconds / this.duration * (p.right - p.left), y = value => p.bottom - (value - low) / (high - low) * (p.bottom - p.top);

    g.font = "10px system-ui";
    g.textBaseline = "middle";
    g.lineWidth = 1;
    for (let value = low; value <= high + step / 2; value += step) {
      g.strokeStyle = Math.abs(value) < step / 1e6 ? colour("--ink-3") : colour("--grid");
      g.beginPath(); g.moveTo(p.left, Math.round(y(value)) + 0.5); g.lineTo(p.right, Math.round(y(value)) + 0.5); g.stroke();
      g.fillStyle = colour("--ink-3");
      g.textAlign = "right";
      g.fillText(this.options.format(value, step < 1 ? 1 : 0), p.left - 5, y(value));
    }
    g.textBaseline = "alphabetic";
    g.textAlign = "center";
    const tick = this.duration > 0.2 ? 0.05 : this.duration > 0.1 ? 0.04 : 0.02;
    for (let seconds = 0; seconds <= this.duration + 1e-9; seconds += tick) g.fillText(String(Math.round(seconds * 1000)), x(seconds), h - 4);

    g.lineWidth = 2;
    g.lineJoin = "round";
    for (const [i, line] of this.lines.entries()) {
      if (line.values.length < 2) continue;
      g.strokeStyle = colour(`--series-${i + 1}`);
      g.beginPath();
      line.values.forEach((value, k) => k ? g.lineTo(x(k * line.period), y(value)) : g.moveTo(x(0), y(value)));
      g.stroke();
    }
    const mark = (seconds, strong) => {
      g.strokeStyle = colour(strong ? "--ink" : "--ink-3");
      g.lineWidth = 1;
      g.beginPath(); g.moveTo(Math.round(x(seconds)) + 0.5, p.top); g.lineTo(Math.round(x(seconds)) + 0.5, p.bottom); g.stroke();
      for (const [i, line] of this.lines.entries()) {
        const value = this.valueAt(line, seconds);
        if (value === null) continue;
        g.fillStyle = colour(`--series-${i + 1}`);
        g.strokeStyle = colour("--back");
        g.lineWidth = 2;
        g.beginPath(); g.arc(x(seconds), y(value), 4, 0, 2 * Math.PI); g.fill(); g.stroke();
      }
    };
    mark(this.time, true);
    if (this.hover !== null) mark(this.hover, false);
  }
}
