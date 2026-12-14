// Side pods: the calibration card of the Galaxy Side pods page. The only place that shows pod status as full words
// (comma 4 and StarPort show an icon and a number only). Every word and colour comes from GET ./api/sidepod/calibration,
// which is the same document the 3X settings use; nothing is worded or coloured here. The one thing the card can do is ask
// for a redo (POST ./api/sidepod/calibration/redo); it never writes anything else.
import { requestJson } from "./startup.js"
import { GxNotice } from "./notice.js"
import { GxState } from "./state.js"
import { GxDialog } from "./dialog.js"

export const API = "./api/sidepod/"
export const POLL_MS = 1000
export const ECHO_TIMEOUT_MS = 5000
export const DOT = { gray: "#8c8c8c", green: "#167f40", yellow: "#ffb800", red: "#c92231" }
export const SIDE_TITLE = { left: "Left pod", right: "Right pod" }
export const WAITING_TEXT = "Will be redone when the next drive starts"
export const NO_ECHO_TEXT = "The pod software did not answer. Try again."
export const MOVED_TEXT = "Pod moved"

const css = document.createElement("style")
css.textContent = `.spc-pod{border-top:1px solid rgba(128,128,128,.25);padding:10px 0}.spc-pod:first-of-type{border-top:0}
.spc-head{display:flex;gap:8px;align-items:center;flex-wrap:wrap}.spc-dot{width:12px;height:12px;border-radius:50%;display:inline-block;flex:none}
.spc-bar{height:8px;border-radius:4px;background:rgba(128,128,128,.25);overflow:hidden;margin:2px 0 6px}.spc-bar>i{display:block;height:100%;background:#167f40}.spc-cal>i{background:#ffb800}
.spc-req{display:grid;grid-template-columns:minmax(140px,1fr) 2fr auto;gap:8px;align-items:center;font-size:.9em}
.spc-fault{color:#c92231}.spc-hint{color:#a87a00}.spc-id{font-size:.85em;opacity:.75}`
document.head.appendChild(css)

const clamp = (n) => Math.max(0, Math.min(100, Number.isFinite(n) ? Math.round(n) : 0))

/** The model of one pod panel from one pod entry of the document. */
export function podPanel(pod, redo = null) {
  const calibrating = ["uncalibrated", "calibrating", "recalibrating"].includes(pod.status)
  const bars = calibrating ? pod.requirements.map((r) => ({
    kind: r.kind, label: r.label, have: r.have, need: r.need, group: r.group,
    percent: r.need > 0 ? clamp((100 * r.have) / r.need) : 0, text: r.text })) : []
  const lines = []
  if (pod.moved) lines.push({ tone: "waiting", text: "The pod has moved. Calibrating again." })
  for (const w of pod.waiting || []) if (!lines.some((l) => l.text === w)) lines.push({ tone: "waiting", text: w })
  for (const r of pod.reasons || []) if (!lines.some((l) => l.text === r.text)) lines.push({ tone: r.severity, text: r.text })
  const busy = redo !== null && redo.pod === pod.serial && redo.state === "waiting"
  return {
    key: pod.serial || pod.side, title: SIDE_TITLE[pod.side] || "Pod (side not known yet)", subtitle: pod.title,
    colour: DOT[pod.colour] || DOT.gray, colourName: pod.colour, identifier: pod.identifier || "",
    status: pod.status_text, percent: calibrating ? clamp(pod.progress) : null,
    refinement: pod.status === "calibrated" ? clamp(pod.refinement) : null,
    moved: !!pod.moved, mountEvents: pod.mountEvents || 0, bars, lines, range: pod.range || "-", showRange: pod.status === "calibrated",
    redoLabel: busy ? "Redoing..." : "Redo calibration", redoDisabled: !pod.connected || busy,
  }
}

/** Panels of a document; "Redo both" exists only when two pods are known. */
export function cardModel(doc, redo = null) {
  if (!doc || !doc.enabled) return { enabled: false, panels: [], both: false, notice: "" }
  const panels = doc.pods.map((p) => podPanel(p, redo))
  const both = doc.pods.filter((p) => p.connected).length >= 2
  const notice = redo?.state === "parked" ? WAITING_TEXT : redo?.state === "silent" ? NO_ECHO_TEXT : ""
  return { enabled: true, live: !!doc.live, panels, both, notice, generation: doc.resetGeneration || "",
    comma: doc.commaCalibrated, redoBoth: redo !== null && redo.pod === "all" && redo.state === "waiting" ? "Redoing..." : "Redo both" }
}

export function confirmText(side) {
  const which = side === "all" ? "both pods" : `the ${side} pod`
  const where = side === "all" ? "on both sides" : "on that side"
  return `Redo the calibration of ${which}? Blind-spot detection ${where} stops until it has calibrated again. ` +
    "This takes some driving: a few stops and starts, a turn or two, and a road with lane markings."
}

/** The redo state machine: idle -> waiting (until the message echoes the generation) -> done | silent (5 s, driving) | parked (no live message). */
export function redoNext(redo, doc, now) {
  if (redo === null) return null
  if (redo.state !== "waiting") return redo
  if (doc && doc.live && doc.resetGeneration === redo.generation) return null
  if (doc && !doc.live) return { ...redo, state: "parked" }
  if (now - redo.sentAt >= ECHO_TIMEOUT_MS) return { ...redo, state: "silent" }
  return redo
}

export const SidePodCalibrationCard = {
  name: "SidePodCalibrationCard",
  components: { GxNotice, GxState, GxDialog },
  props: { unauthorized: { type: Function, required: true } },
  data: () => ({ doc: null, error: "", redo: null, confirming: null }),
  computed: {
    model() { return cardModel(this.doc, this.redo) },
  },
  async mounted() {
    this.alive = true
    await this.poll()
  },
  beforeUnmount() { this.alive = false; clearTimeout(this.timer) },
  methods: {
    async poll() {
      if (!this.alive) return
      try {
        this.doc = await requestJson(`${API}calibration`, { timeout: 8000 })
        this.error = ""
        this.redo = redoNext(this.redo, this.doc, Date.now())
      } catch (error) {
        if (error.status === 401) this.unauthorized()
        this.error = error.message || "The side-pod status is not available."
      }
      this.timer = setTimeout(() => this.poll(), POLL_MS)
    },
    ask(panelKey) {
      const panel = this.model.panels.find((p) => p.key === panelKey)
      this.confirming = panelKey === "all" ? { pod: "all", side: "all" } : { pod: panelKey, side: (panel?.title || "").split(" ")[0].toLowerCase() }
    },
    async send() {
      const { pod } = this.confirming
      this.confirming = null
      try {
        const answer = await requestJson(`${API}calibration/redo`, { request: { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ pod }) } })
        this.redo = { pod, generation: answer.generation, state: "waiting", sentAt: Date.now() }
      } catch (error) {
        if (error.status === 401) this.unauthorized()
        this.error = error.message || "The request could not be sent."
      }
    },
    confirmText,
  },
  template: `<section class="gx-card" v-if="model.enabled || error"><h3 class="gx-section__title">Calibration</h3>
    <GxNotice v-if="error" tone="danger">{{ error }}</GxNotice>
    <GxNotice v-if="model.notice" tone="info">{{ model.notice }}</GxNotice>
    <p v-if="model.enabled && !model.panels.length" class="gx-note">No pod has been connected.</p>
    <p v-if="model.enabled && !model.live && model.panels.length" class="gx-note">Showing the saved state; live status appears while driving.</p>
    <div v-for="p in model.panels" :key="p.key" class="spc-pod">
      <div class="spc-head"><span class="spc-dot" :style="{background: p.colour}" :title="p.colourName"></span><strong>{{ p.title }}</strong>
        <span class="gx-note">{{ p.status }}{{ p.percent !== null ? " " + p.percent + " %" : "" }}</span>
        <span v-if="p.moved" class="gx-note">{{ ${JSON.stringify(MOVED_TEXT)} }}</span>
        <span v-if="p.identifier" class="spc-id">{{ p.identifier }}</span>
        <button class="gx-btn" type="button" style="margin-left:auto" :disabled="p.redoDisabled" @click="ask(p.key)">{{ p.redoLabel }}</button></div>
      <div v-if="p.percent !== null" class="spc-bar spc-cal" role="progressbar" :aria-valuenow="p.percent" aria-valuemin="0" aria-valuemax="100"><i :style="{width: p.percent + '%'}"></i></div>
      <div v-for="b in p.bars" :key="b.kind" class="spc-req"><span>{{ b.label }}</span>
        <div class="spc-bar"><i :style="{width: b.percent + '%'}"></i></div><span>{{ b.have }} / {{ b.need }}</span></div>
      <p v-if="p.refinement !== null && p.refinement < 100" class="gx-note">Refining {{ p.refinement }} %</p>
      <p v-for="l in p.lines" :key="l.text" class="gx-note" :class="{'spc-fault': l.tone === 'fault', 'spc-hint': l.tone === 'hint'}">{{ l.text }}</p>
      <p v-if="p.showRange" class="gx-note">Range: {{ p.range }}</p></div>
    <div v-if="model.both" class="gx-row"><button class="gx-btn" type="button" :disabled="redo && redo.state === 'waiting'" @click="ask('all')">{{ model.redoBoth }}</button></div>
    <GxDialog v-if="confirming" labelledby="spc-confirm-title" describedby="spc-confirm-text" @close="confirming = null">
      <h3 id="spc-confirm-title" class="gx-section__title">Redo calibration</h3><p id="spc-confirm-text">{{ confirmText(confirming.side) }}</p>
      <div class="gx-row"><button class="gx-btn" type="button" @click="confirming = null">Cancel</button><button class="gx-btn gx-btn--primary" type="button" @click="send">Redo</button></div>
    </GxDialog></section>`,
}
