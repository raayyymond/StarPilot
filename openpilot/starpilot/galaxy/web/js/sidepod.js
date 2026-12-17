// Side pods: recorded pod data of a route. Routes with a health badge per segment, a timeline (presence, latency,
// jitter, sync offset with its bound; click to seek), and a frame view (four cameras, a top-down panel). Every number
// comes from ./api/sidepod/* which returns the same documents as `podinspect --json`.
import { requestJson } from "./startup.js"
import { GxNotice } from "./notice.js"
import { GxState } from "./state.js"
import { SidePodCalibrationCard } from "./sidepod-calibration.js"

const API = "./api/sidepod/"
const CAMS = ["lf", "lr", "rf", "rr"]
const COLORS = ["#4aa3ff", "#ff9f43", "#2ed573", "#ff6b81"]   // by camera
const KINDS = ["frameMeta", "detections", "lanes", "video", "imu"]
const BADGE = { ok: "#2ed573", warn: "#ffb020", bad: "#ff4757" }
const ZONE = { unknown: "rgba(150,150,150,.35)", free: "rgba(46,213,115,.25)", occupied: "rgba(255,71,87,.4)" }
const PAD = { l: 104, r: 8, t: 6, b: 16 }   // the same x scale in every plot, so the cursor lines up

const css = document.createElement("style")
css.textContent = `.sp-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:8px}
.sp-cams{display:grid;grid-template-columns:1fr 1fr;gap:6px}.sp-cams canvas,.sp-cams div{width:100%;background:rgba(128,128,128,.18);border-radius:6px;aspect-ratio:320/208}
.sp-row{display:flex;gap:6px;align-items:center;flex-wrap:wrap}.sp-route{cursor:pointer;padding:6px 8px;border-radius:8px}
.sp-route.on,.sp-route:hover{background:rgba(128,128,128,.18)}.sp-seg{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:2px}
.sp-plot{width:100%;height:120px;display:block;cursor:crosshair}.sp-find{font-size:.85em}.sp-bad{color:#ff4757}.sp-warn{color:#ffb020}
.sp-top{width:100%;max-width:340px;aspect-ratio:300/420;background:rgba(128,128,128,.12);border-radius:6px}`
document.head.appendChild(css)

const rounded = (x, n = 1) => x == null ? "-" : Number(x).toFixed(n)

export const SidePodPage = {
  name: "SidePodPage",
  components: { GxNotice, GxState, SidePodCalibrationCard },
  props: { mode: { type: String, required: true }, unauthorized: { type: Function, required: true } },
  data: () => ({ routes: null, error: "", route: "", summary: null, streams: null, sync: null, t: 0, info: null, kind: "detections",
    overlay: { dets: true, lanes: true }, notes: {}, video: null, busy: false, top: null, cams: CAMS, cursor: 0 }),
  computed: {
    duration() { return this.summary?.duration_s || 0 },
    findings() { return this.summary?.findings || [] },
  },
  async mounted() {
    this.token = {}
    this.timer = null
    this.get("capabilities", {}).then(doc => { this.video = doc }, () => {})      // can this device decode the pod video?
    await this.loadRoutes()
  },
  beforeUnmount() { clearTimeout(this.timer); this.token = null },
  watch: { kind() { this.drawAll() }, overlay: { deep: true, handler() { this.showFrames() } } },
  methods: {
    rounded,
    badge(health) { return BADGE[health] || "#888" },
    async get(path, params) {
      const query = new URLSearchParams(params).toString()
      const url = `${API}${path}?${query}`
      try { return await requestJson(url, { timeout: 60000 }) }
      catch (error) {
        if (error.status === 401) this.unauthorized()
        throw error
      }
    },
    async loadRoutes() {
      try {
        const doc = await this.get("routes", { limit: 30 })
        this.routes = doc.routes
        this.error = ""
        for (const r of this.routes) {   // badges one route at a time, newest first
          if (this.token === null) return
          try { const h = await this.get("routes", { route: r.route, health: 1 }); r.segments = h.routes[0]?.segments || r.segments } catch { /* badge stays grey */ }
        }
      } catch (error) { this.error = error.message || "The recordings could not be listed." }
    },
    async open(route) {
      this.route = route; this.summary = this.streams = this.sync = this.info = this.top = null; this.error = ""; this.busy = true
      try {
        const [summary, streams, sync] = await Promise.all([this.get("summary", { route }), this.get("streams", { route, series: 160, limit: 50 }),
          this.get("sync", { route, limit: 300 })].map(p => p.catch(error => { if (error.status === 404) throw error; return null })))
        this.summary = summary; this.streams = streams; this.sync = sync
        this.t = 0
        await this.$nextTick()
        this.drawAll()
        this.seek(this.t)
      } catch (error) { this.error = error.message || "This route could not be read." }
      this.busy = false
    },
    // ---- seek / frames ----
    seek(t) {
      this.t = Math.max(0, Math.min(this.duration || t, t))
      clearTimeout(this.timer)
      this.timer = setTimeout(() => { this.showFrames(); this.drawAll() }, 90)
    },
    async step(direction) {
      const next = direction > 0 ? this.info?.next_t : this.info?.prev_t
      if (next != null) { this.t = next; this.showFrames(); this.drawAll() }
    },
    showFrames() {
      if (!this.route || !this.token) return
      const overlay = Object.keys(this.overlay).filter(k => this.overlay[k]).join(",") || "none"
      const t = this.t, mine = {}
      this.token.frame = mine
      CAMS.forEach(cam => {
        const canvas = this.$refs["cam_" + cam]?.[0] || this.$refs["cam_" + cam]
        if (!canvas) return
        if (this.video && !this.video.video_decode) { this.notes[cam] = "no video decoder on this device"; return }
        const image = new Image()
        image.onload = () => {
          if (this.token?.frame !== mine) return
          canvas.width = image.width; canvas.height = image.height
          canvas.getContext("2d").drawImage(image, 0, 0)
          this.notes[cam] = ""
        }
        image.onerror = () => { if (this.token?.frame === mine) this.notes[cam] = "no picture for this camera at this time" }
        image.src = `${API}frame.jpg?${new URLSearchParams({ route: this.route, cam, t, overlay, width: 480 })}`
      })
      const reference = this.info?.cam || "lf"
      this.get("frame/info", { route: this.route, cam: reference, t }).then(info => { if (this.token?.frame === mine) this.info = info }, () => {})
      this.get("tracks", { route: this.route, t0: t - 0.1, t1: t + 0.1, limit: 1, lanes: 1 }).then(doc => {
        if (this.token?.frame !== mine) return
        this.top = doc.records[0] ? { record: doc.records[0], geometry: doc.zone_geometry } : null
        this.drawTop()
      }, () => { this.top = null; this.drawTop() })
    },
    // ---- plots ----
    axis(canvas) {
      const dpr = window.devicePixelRatio || 1, w = canvas.clientWidth, h = canvas.clientHeight
      canvas.width = w * dpr; canvas.height = h * dpr
      const g = canvas.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0)
      g.clearRect(0, 0, w, h); g.font = "10px sans-serif"
      g.fillStyle = g.strokeStyle = getComputedStyle(canvas).color
      return { g, w, h, x: t => PAD.l + (t / (this.duration || 1)) * (w - PAD.l - PAD.r) }
    },
    cursor_(a) { a.g.save(); a.g.strokeStyle = "#ff4757"; a.g.beginPath(); a.g.moveTo(a.x(this.t), 0); a.g.lineTo(a.x(this.t), a.h); a.g.stroke(); a.g.restore() },
    plot(name, lines, unit, band = null) {
      const canvas = this.$refs[name]
      if (!canvas) return
      const a = this.axis(canvas), { g } = a
      const values = lines.flatMap(l => l.y.filter(v => v != null)).concat(band ? band.flatMap(b => [...b.lo, ...b.hi]) : [])
      if (!values.length) { g.fillText("no data", PAD.l + 4, 20); return }
      let lo = Math.min(...values), hi = Math.max(...values)
      if (hi - lo < 1e-9) { hi += 1; lo -= 1 }
      const y = v => PAD.t + (1 - (v - lo) / (hi - lo)) * (a.h - PAD.t - PAD.b)
      g.globalAlpha = 0.5; g.fillText(`${rounded(hi, 2)} ${unit}`, 2, 12); g.fillText(rounded(lo, 2), 2, a.h - PAD.b); g.globalAlpha = 1
      for (const b of band || []) {
        g.fillStyle = b.color + "33"; g.beginPath()
        b.t.forEach((t, i) => g[i ? "lineTo" : "moveTo"](a.x(t), y(b.hi[i])))
        for (let i = b.t.length - 1; i >= 0; i--) g.lineTo(a.x(b.t[i]), y(b.lo[i]))
        g.fill()
      }
      for (const l of lines) {
        g.strokeStyle = l.color; g.globalAlpha = l.alpha || 1; g.beginPath()
        let pen = false
        l.t.forEach((t, i) => { if (l.y[i] == null) { pen = false; return } g[pen ? "lineTo" : "moveTo"](a.x(t), y(l.y[i])); pen = true })
        g.stroke(); g.globalAlpha = 1
      }
      this.cursor_(a)
    },
    series(field) {
      const lines = []
      for (const s of this.streams?.streams || []) {
        if (s.kind !== this.kind || !s.series || s.cam == null) continue
        const e = s.series, color = COLORS[CAMS.indexOf(s.cam)]
        const t = e[field].map((_, i) => e.t0 + (i + 0.5) * e.bin_s)
        lines.push({ t, y: e[field], color, alpha: field.includes("max") ? 0.45 : 1 })
      }
      return lines
    },
    drawPresence() {
      const canvas = this.$refs.presence
      if (!canvas) return
      const rows = (this.streams?.streams || []).slice().sort((p, q) => (p.pod - q.pod) || String(p.cam).localeCompare(String(q.cam)) || KINDS.indexOf(p.kind) - KINDS.indexOf(q.kind))
      canvas.style.height = `${Math.max(40, rows.length * 13 + 20)}px`
      const a = this.axis(canvas), { g } = a
      rows.forEach((s, i) => {
        const y = 4 + i * 13
        g.globalAlpha = 0.8; g.fillText(`${s.cam || "pod" + s.pod} ${s.kind}`, 2, y + 9); g.globalAlpha = 1
        const lost = Object.values(s.lost || {}).reduce((p, q) => p + q, 0)
        g.fillStyle = s.cam ? COLORS[CAMS.indexOf(s.cam)] : "#9b59b6"
        for (const [t0, t1] of s.presence) g.fillRect(a.x(t0), y, Math.max(1.5, a.x(t1) - a.x(t0)), 9)
        if (lost) { g.fillStyle = BADGE.bad; g.fillText(String(lost), a.w - PAD.r - 18, y + 9) }
      })
      if (!rows.length) g.fillText("no pod streams in this recording", PAD.l, 20)
      this.cursor_(a)
    },
    drawSync() {
      const lines = [], band = []
      const colors = ["#4aa3ff", "#ff9f43"]
      for (const p of this.sync?.pods || []) {
        const t = p.series.map(r => r.t), c = colors[p.pod % 2]
        lines.push({ t, y: p.series.map(r => r.offset_us), color: c })
        band.push({ t, color: c, lo: p.series.map(r => r.offset_us - r.bound_us), hi: p.series.map(r => r.offset_us + r.bound_us) })
      }
      this.plot("syncplot", lines, "us offset +- bound", band)
    },
    tempText(p) {   // the number: min / median / max of the readings (never a missing reading as 0), the protection level, seconds without a reading
      const t = p.temperature
      if (!t) return ""
      const c = v => (v == null ? "-" : rounded(v, 1))
      return `pod ${p.pod} ${p.side}: chip ${c(t.min_c)} / ${c(t.median_c)} / ${c(t.max_c)} C (min / median / max), protection level up to ${t.max_level}` +
        (t.no_reading_s ? `, no reading for ${rounded(t.no_reading_s, 0)} s` : "")
    },
    drawTemp() {   // the course of the chip temperature per pod (maximum per bin) with the protection limits as faint lines
      const lines = [], colors = ["#4aa3ff", "#ff9f43"]
      for (const p of this.summary?.pods || []) {
        const e = p.temperature?.series
        if (!e) continue
        lines.push({ t: e.temp_max_c.map((_, i) => e.t0 + (i + 0.5) * e.bin_s), y: e.temp_max_c, color: colors[p.pod % 2] })
      }
      const lim = this.tempLimits()
      if (lines.length && lim) for (const x of lim) lines.push({ t: [0, this.duration], y: [x, x], color: "#ff4757", alpha: 0.3 })
      this.plot("tempplot", lines, "C pod chip temperature")
    },
    tempLimits() {   // the protection limits (from the data) when some pod came near the first one, else null: then no limit lines and no note
      const t0 = (this.summary?.pods || []).find(p => p.temperature)?.temperature
      if (!t0) return null
      const hot = (this.summary.pods || []).some(p => (p.temperature?.max_c ?? 0) >= t0.limits_c[0] - t0.near_margin_c)
      return hot ? t0.limits_c : null
    },
    tempCaption() {
      const lim = this.tempLimits()
      return "Pod chip temperature" + (lim ? ` (faint lines: the ${lim.join(" / ")} C protection limits)` : "")
    },
    drawAll() {
      this.drawPresence()
      this.drawTemp()
      this.plot("latplot", this.series("total_p50_ms").concat(this.series("total_max_ms")), "ms glass to comma")
      this.plot("jitplot", this.series("jitter_max_us"), "us arrival jitter")
      this.drawSync()
    },
    click(event) {
      const r = event.currentTarget.getBoundingClientRect()
      const f = (event.clientX - r.left - PAD.l) / (r.width - PAD.l - PAD.r)
      this.seek(Math.max(0, Math.min(1, f)) * this.duration)
    },
    drawTop() {
      const canvas = this.$refs.top
      if (!canvas) return
      const w = 300, h = 420, g = canvas.getContext("2d")
      canvas.width = w; canvas.height = h; g.clearRect(0, 0, w, h)
      g.fillStyle = g.strokeStyle = getComputedStyle(canvas).color; g.font = "10px sans-serif"
      const X0 = -15, X1 = 40, Y = 9, sx = x => w / 2 - (x * w) / (2 * Y), sy = x => h - ((x - X0) / (X1 - X0)) * h
      if (!this.top) { g.fillText("no tracks at this time", 10, 20); return }
      const { record, geometry } = this.top
      for (const [side, z] of Object.entries(record.zones)) {
        const sgn = side === "left" ? 1 : -1, a = geometry.ego_half_width + geometry.lat_min, b = geometry.ego_half_width + geometry.lat_max
        g.fillStyle = ZONE[z.state] || ZONE.unknown
        const x0 = geometry.ego_rear - geometry.bsz_behind, x1 = geometry.ego_front
        g.fillRect(sgn > 0 ? sx(b) : sx(-a), sy(x1), (b - a) * w / (2 * Y), ((x1 - x0) * h) / (X1 - X0))
        g.fillStyle = g.strokeStyle; g.fillText(`${side}: ${z.state}${z.reason !== "none" ? " (" + z.reason + ")" : ""}`, side === "left" ? 4 : w - 150, h - 4)
      }
      g.strokeStyle = "rgba(128,128,128,.8)"
      const ego = { hw: geometry.ego_half_width }
      g.strokeRect(sx(ego.hw), sy(geometry.ego_front), (2 * ego.hw * w) / (2 * Y), ((geometry.ego_front - geometry.ego_rear) * h) / (X1 - X0))
      const lanes = record.lanes
      for (const b of lanes?.boundaries || []) {
        g.strokeStyle = b.kind === "roadEdge" ? "#ff9f43" : "#4aa3ff"; g.beginPath(); let pen = false
        b.y.forEach((y, i) => { if (y == null) { pen = false; return } g[pen ? "lineTo" : "moveTo"](sx(y), sy(lanes.stations_m[i])); pen = true })
        g.stroke()
      }
      for (const t of record.tracks) {
        g.save(); g.translate(sx(t.y), sy(t.x)); g.rotate(-t.heading)   // heading 0 = forward = up on the canvas
        g.strokeStyle = "#ff6bd6"; g.lineWidth = 2
        g.strokeRect(-(t.width * w) / (4 * Y), -((t.length * h) / (X1 - X0)) / 2, (t.width * w) / (2 * Y), (t.length * h) / (X1 - X0))
        g.restore(); g.fillStyle = "#ff6bd6"; g.fillText(`#${t.id}`, sx(t.y) + 8, sy(t.x))
      }
    },
  },
  template: `<div class="gx-view">
    <header class="gx-settings__header gx-page-header"><div><h2>Side pods</h2></div></header>
    <p class="gx-note">Recorded pod data: link health, time sync, latency, camera frames and tracks. Local connection only.</p>
    <SidePodCalibrationCard :unauthorized="unauthorized" />
    <GxNotice v-if="error" tone="danger">{{ error }}</GxNotice>
    <GxNotice v-if="video && !video.video_decode" tone="warn">{{ video.video_note }}</GxNotice>
    <section class="gx-card"><h3 class="gx-section__title">Routes</h3>
      <GxState v-if="!routes && !error" loading>Looking for recordings…</GxState>
      <p v-else-if="routes && !routes.length" class="gx-note">No recording with side-pod data was found.</p>
      <div v-for="r in routes" :key="r.route" class="sp-route" :class="{on: r.route === route}" @click="open(r.route)">
        <div class="sp-row"><strong>{{ r.route }}</strong><span class="gx-note">{{ r.segment_count }} segments · {{ r.cameras.join(' ') || 'no video' }}<span v-if="r.duration_s"> · {{ rounded(r.duration_s, 0) }} s</span><span v-if="r.layout === 'legacy'" :title="r.notes && r.notes[0]"> · legacy recording</span><span v-if="r.error"> · {{ r.error.message }}</span></span></div>
        <div><span v-for="s in r.segments" :key="s.segment" class="sp-seg" :style="{background: badge(s.health)}" :title="'segment ' + s.segment + ': ' + (s.health || 'not analysed') + (s.counts ? ' ' + JSON.stringify(s.counts) : '')"></span></div>
      </div>
    </section>
    <GxState v-if="busy" loading>Reading {{ route }}…</GxState>
    <template v-if="summary">
      <section class="gx-card"><h3 class="gx-section__title">Health</h3>
        <p v-for="n in summary.notes || []" :key="n" class="gx-note">{{ n }}</p>
        <p v-for="p in summary.pods || []" :key="'temp' + p.pod" class="gx-note">{{ tempText(p) }}</p>
        <p v-if="!findings.length" class="gx-note">No findings in {{ rounded(duration, 1) }} s.</p>
        <div v-for="(f, i) in findings" :key="i" class="sp-find" :class="f.severity === 'error' ? 'sp-bad' : 'sp-warn'">
          {{ f.code }} · pod {{ f.pod }}<span v-if="f.camera"> {{ f.camera }}</span> · {{ f.count }} (first at {{ rounded(f.first_t, 1) }} s)<span v-if="f.level"> · protection level {{ f.level }}</span><span v-if="f.temp_c"> · {{ f.temp_c }} C</span></div>
      </section>
      <section class="gx-card"><h3 class="gx-section__title">Timeline <span class="gx-note">click to seek · {{ rounded(t, 2) }} s</span></h3>
        <canvas ref="presence" class="sp-plot" @click="click"></canvas>
        <div class="sp-row"><span class="gx-note">Latency and jitter of</span>
          <select v-model="kind" aria-label="Stream"><option v-for="k in ['frameMeta','detections','lanes','video']" :key="k" :value="k">{{ k }}</option></select>
          <span v-for="(c, i) in cams" :key="c" class="gx-note"><span class="sp-seg" :style="{background: ['#4aa3ff','#ff9f43','#2ed573','#ff6b81'][i]}"></span>{{ c }}</span></div>
        <canvas ref="latplot" class="sp-plot" @click="click"></canvas>
        <canvas ref="jitplot" class="sp-plot" @click="click"></canvas>
        <p class="gx-note">{{ tempCaption() }}</p>
        <canvas ref="tempplot" class="sp-plot" @click="click"></canvas>
        <p class="gx-note">Sync offset of the online estimate (relative to its first value), band = bound</p>
        <canvas ref="syncplot" class="sp-plot" @click="click"></canvas>
      </section>
      <section class="gx-card"><h3 class="gx-section__title">Frames <span class="gx-note">{{ info ? 'frame ' + info.frame_id + ' at ' + rounded(info.t, 3) + ' s, sync ' + (info.sync || '-') : '' }}</span></h3>
        <div class="sp-row">
          <button class="gx-btn" type="button" :disabled="info?.prev_t == null" @click="step(-1)" aria-label="Previous frame">◀</button>
          <input type="range" min="0" :max="duration" step="0.05" :value="t" style="flex:1" aria-label="Time" @input="seek(+$event.target.value)">
          <button class="gx-btn" type="button" :disabled="info?.next_t == null" @click="step(1)" aria-label="Next frame">▶</button>
          <label><input type="checkbox" v-model="overlay.dets"> detections</label><label><input type="checkbox" v-model="overlay.lanes"> lanes</label></div>
        <div class="sp-grid"><div class="sp-cams">
          <div v-for="c in cams" :key="c" style="position:relative"><canvas :ref="'cam_' + c"></canvas><small class="gx-note" style="position:absolute;left:6px;top:4px">{{ c }} {{ notes[c] }}</small></div></div>
          <canvas ref="top" class="sp-top"></canvas></div>
      </section>
    </template>
  </div>`,
}
