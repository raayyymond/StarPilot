// The timeline: time axis, event marks, value strips, playhead and chosen range.  Drag = scrub, wheel = zoom,
// shift + wheel = slide, click on an event mark = jump, double click = show everything.
"use strict";

const EVENT_COLOUR = { fault: "#ff5a5a", link: "#ff9d3b", missing: "#b9bbc2", sync: "#d07bff", temp: "#ffd23b",
  comma: "#4fc3ff", bookmark: "#5dff8a", snapshot: "#ffffff", zone: "#ff4fa0" };
const SERIES_COLOUR = ["#4fc3ff", "#ffb14f", "#7dff7d", "#ff6fcf"];

function fmtTime(t, decimals = 2) {
  const scale = 10 ** decimals, n = Math.round(Math.max(0, t) * scale);
  const m = Math.floor(n / (60 * scale));
  return `${m}:${((n - m * 60 * scale) / scale).toFixed(decimals).padStart(decimals ? decimals + 3 : 2, "0")}`;
}

class Timeline {
  constructor(canvas, { onSeek, onHover }) {
    this.canvas = canvas;
    this.onSeek = onSeek;
    this.onHover = onHover;
    this.LABEL = 84;
    this.reset(0);
    canvas.addEventListener("pointerdown", (e) => this.down(e));
    canvas.addEventListener("pointermove", (e) => this.move(e));
    canvas.addEventListener("pointerup", () => { this.drag = false; });
    canvas.addEventListener("pointercancel", () => { this.drag = false; });
    canvas.addEventListener("pointerleave", () => this.onHover(null));
    canvas.addEventListener("dblclick", () => { this.t0 = 0; this.t1 = this.duration; this.draw(); });
    canvas.addEventListener("wheel", (e) => this.wheel(e), { passive: false });
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  reset(duration) {
    this.duration = duration;
    this.t0 = 0;
    this.t1 = duration || 1;
    this.cursor = 0;
    this.range = [null, null];
    this.events = [];
    this.spans = {};
    this.strips = [];               // [{title, unit, note, series}]
    this.hidden = new Set();        // event kinds switched off
    this.base = null;
  }

  shownEvents() { return this.events.filter((e) => !this.hidden.has(e.kind)); }

  set(fields) { Object.assign(this, fields); this.draw(); }

  x(t) { return this.LABEL + (t - this.t0) / (this.t1 - this.t0) * (this.w - this.LABEL); }
  t(x) { return Math.max(0, Math.min(this.duration, this.t0 + (x - this.LABEL) / (this.w - this.LABEL) * (this.t1 - this.t0))); }

  down(e) {
    if (!this.duration) return;
    const hit = e.offsetY < 34 && this.eventAt(e.offsetX);
    if (hit) return this.onSeek(hit.t);
    this.drag = true;
    this.canvas.setPointerCapture(e.pointerId);
    this.onSeek(this.t(e.offsetX));
  }

  move(e) {
    if (this.drag) this.onSeek(this.t(e.offsetX));
    const hit = e.offsetY < 34 && this.eventAt(e.offsetX);
    this.onHover(hit ? `${fmtTime(hit.t)}  ${hit.kind}: ${hit.text}` : null, e.clientX, e.clientY);
  }

  eventAt(x) {
    let best = null, d = 6;
    for (const ev of this.shownEvents()) {
      const k = Math.abs(this.x(ev.t) - x);
      if (k < d) { d = k; best = ev; }
    }
    return best;
  }

  wheel(e) {
    e.preventDefault();
    if (!this.duration) return;
    const span = this.t1 - this.t0;
    let t0 = this.t0, t1 = this.t1;
    if (e.shiftKey || Math.abs(e.deltaX) > Math.abs(e.deltaY)) {
      const d = (e.deltaX || e.deltaY) / 500 * span;
      t0 += d; t1 += d;
    } else {
      const at = this.t(e.offsetX), f = e.deltaY > 0 ? 1.25 : 0.8;
      const next = Math.max(2, Math.min(this.duration, span * f));
      t0 = at - (at - this.t0) * next / span;
      t1 = t0 + next;
    }
    const w = Math.min(t1 - t0, this.duration);
    t0 = Math.max(0, Math.min(this.duration - w, t0));
    this.t0 = t0; this.t1 = t0 + w;
    this.draw();
  }

  // keep the playhead in view while playing
  setCursor(t, follow) {
    this.cursor = t;
    if (follow && this.duration && (t > this.t1 || t < this.t0)) {
      const w = this.t1 - this.t0;
      this.t0 = Math.max(0, Math.min(this.duration - w, t - w * 0.1));
      this.t1 = this.t0 + w;
      this.base = null;
      this.paint();
    } else this.paint();
  }

  draw() {
    this.base = null;
    if (!this.pending) this.pending = requestAnimationFrame(() => { this.pending = 0; this.paint(); });
  }

  paint() {
    const dpr = window.devicePixelRatio || 1;
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    if (!w || !h) return;
    this.w = w;
    if (!this.base || this.base.width !== Math.round(w * dpr) || this.base.height !== Math.round(h * dpr)) this.paintBase(w, h, dpr);
    this.canvas.width = this.base.width;
    this.canvas.height = this.base.height;
    const ctx = this.canvas.getContext("2d");
    ctx.drawImage(this.base, 0, 0);
    ctx.scale(dpr, dpr);
    const x = this.x(this.cursor);
    if (this.duration && x >= this.LABEL && x <= w) {
      ctx.fillStyle = "#fff";
      ctx.fillRect(x - 1, 0, 2, h);
    }
  }

  paintBase(w, h, dpr) {
    const c = this.base = document.createElement("canvas");
    c.width = Math.round(w * dpr); c.height = Math.round(h * dpr);
    const ctx = c.getContext("2d");
    ctx.scale(dpr, dpr);
    ctx.fillStyle = "#1a1b1f";
    ctx.fillRect(0, 0, w, h);
    ctx.font = "11px system-ui, sans-serif";
    if (!this.duration) return;
    const L = this.LABEL;
    ctx.save();
    ctx.beginPath(); ctx.rect(L, 0, w - L, h); ctx.clip();

    const [a, b] = this.range;
    if (a !== null || b !== null) {
      const xa = this.x(a ?? 0), xb = this.x(b ?? this.duration);
      ctx.fillStyle = "#2563b844";
      ctx.fillRect(xa, 0, xb - xa, h);
      ctx.fillStyle = "#3b7fdd";
      ctx.fillRect(xa, 0, 2, h); ctx.fillRect(xb - 2, 0, 2, h);
    }
    for (const [sa, sb] of this.spans.missing || []) {          // hatched: something is missing here
      const xa = this.x(sa), xb = Math.max(this.x(sb), xa + 2);
      ctx.save();
      ctx.beginPath(); ctx.rect(xa, 16, xb - xa, h - 16); ctx.clip();
      ctx.strokeStyle = "#ffffff30";
      for (let x = Math.floor((Math.max(xa, L) - h) / 8) * 8; x < Math.min(xb, w); x += 8) {
        ctx.beginPath(); ctx.moveTo(x, h); ctx.lineTo(x + h, 0); ctx.stroke();
      }
      ctx.restore();
    }
    const span = this.t1 - this.t0;
    const step = [0.5, 1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 1200].find((s) => span / s <= (w - L) / 70) || 3600;
    ctx.fillStyle = "#9a9ca4";
    ctx.textBaseline = "top";
    for (let t = Math.ceil(this.t0 / step) * step; t <= this.t1; t += step) {
      ctx.fillRect(this.x(t), 0, 1, 4);
      ctx.fillText(fmtTime(t, step < 1 ? 1 : 0), this.x(t) + 3, 2);
    }
    ctx.fillStyle = "#3b7a4a";                                  // car moving
    for (const [sa, sb] of this.spans.moving || []) ctx.fillRect(this.x(sa), 14, Math.max(1, this.x(sb) - this.x(sa)), 3);
    for (const ev of this.shownEvents()) {
      const x = this.x(ev.t);
      if (x < L - 6 || x > w + 6) continue;
      ctx.fillStyle = EVENT_COLOUR[ev.kind] || "#ccc";
      ctx.beginPath(); ctx.moveTo(x - 4, 20); ctx.lineTo(x + 4, 20); ctx.lineTo(x, 31); ctx.fill();
    }
    ctx.restore();

    ctx.fillStyle = "#9a9ca4";
    ctx.textBaseline = "middle";
    ctx.fillText("events", 4, 26);
    const top = 34, rowH = (h - top) / Math.max(1, this.strips.length);
    this.strips.forEach((s, n) => this.paintStrip(ctx, s, top + n * rowH, rowH, w));
  }

  paintStrip(ctx, strip, y, h, w) {
    const L = this.LABEL;
    ctx.fillStyle = "#33353c";
    ctx.fillRect(0, y, w, 1);
    let lo = Infinity, hi = -Infinity;
    for (const s of strip.series) for (const v of s.v) if (v !== null) { if (v < lo) lo = v; if (v > hi) hi = v; }
    ctx.fillStyle = "#c8cad0";
    ctx.textBaseline = "top";
    ctx.fillText(strip.title, 4, y + 3, L - 8);
    if (lo === Infinity) {
      ctx.fillStyle = "#777a83";
      ctx.fillText(strip.note || "no data", L + 6, y + 3);
      return;
    }
    if (hi - lo < 1e-9) hi = lo + 1;
    ctx.fillStyle = "#777a83";
    ctx.fillText(`${+lo.toFixed(1)} .. ${+hi.toFixed(1)} ${strip.unit || ""}`, 4, y + 16, L - 8);
    ctx.save();
    ctx.beginPath(); ctx.rect(L, y, w - L, h); ctx.clip();
    const py = (v) => y + h - 3 - (v - lo) / (hi - lo) * (h - 6);
    if (lo < 0 && hi > 0) { ctx.fillStyle = "#44464d"; ctx.fillRect(L, py(0), w - L, 1); }
    strip.series.forEach((s, k) => {
      ctx.strokeStyle = SERIES_COLOUR[k % SERIES_COLOUR.length];
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      // one min / max pair per pixel column; a null or a hole in time breaks the line
      let col = null, mn = 0, mx = 0, pen = false, prevT = null;
      const emit = () => {
        if (col === null) return;
        if (pen) ctx.lineTo(col, py(mn)); else ctx.moveTo(col, py(mn));
        ctx.lineTo(col + 0.5, py(mx));
        pen = true; col = null;
      };
      for (let i = 0; i < s.t.length; i++) {
        const t = s.t[i], v = s.v[i];
        if (t < this.t0 - 2 || t > this.t1 + 2) continue;
        if (v === null || (prevT !== null && t - prevT > 1.5)) { emit(); pen = false; }
        prevT = t;
        if (v === null) continue;
        const x = Math.floor(this.x(t));
        if (x !== col) { emit(); col = x; mn = mx = v; }
        else { if (v < mn) mn = v; if (v > mx) mx = v; }
      }
      emit();
      ctx.stroke();
    });
    if (strip.series.length > 1) {                              // which colour is which, on a dark patch over the curves
      const wide = Math.max(...strip.series.map((s) => ctx.measureText(s.label).width)) + 8;
      ctx.fillStyle = "#1a1b1fdd";
      ctx.fillRect(w - wide - 2, y + 2, wide, strip.series.length * 11 + 2);
      ctx.textBaseline = "top";
      strip.series.forEach((s, k) => {
        ctx.fillStyle = SERIES_COLOUR[k % SERIES_COLOUR.length];
        ctx.fillText(s.label, w - wide + 2, y + 3 + k * 11);
      });
    }
    ctx.restore();
  }
}
