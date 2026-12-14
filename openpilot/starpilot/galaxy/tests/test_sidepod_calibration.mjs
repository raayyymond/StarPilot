// State logic of the Side pods calibration card. Needs node (the pod build host has none: run it where node exists).
import assert from "node:assert/strict"

globalThis.document = { createElement: () => ({}), head: { appendChild() {} } }
const { podPanel, cardModel, redoNext, confirmText, DOT, ECHO_TIMEOUT_MS, WAITING_TEXT, NO_ECHO_TEXT } = await import("../web/js/sidepod-calibration.js")

const pod = (over = {}) => ({ serial: "A1", side: "left", title: "Left, detected", connected: true, colour: "green", mark: "", identifier: "A1",
  status: "calibrating", status_text: "Calibrating", progress: 40, refinement: 0, moved: false, mountEvents: 0,
  requirements: [{ kind: "headingEvents", label: "Stops and starts", have: 2, need: 4, group: 0, text: "Needs a few stops and starts" }],
  waiting: ["Needs a few stops and starts"], reasons: [], range: "-", ...over })
const doc = (pods, over = {}) => ({ enabled: true, live: true, resetGeneration: "", commaCalibrated: true, pods, ...over })

// colour dot and identifier come from the document
let panel = podPanel(pod({ colour: "yellow", identifier: "A1 · Left" }))
assert.equal(panel.colour, DOT.yellow)
assert.equal(panel.identifier, "A1 · Left")
assert.equal(podPanel(pod({ colour: "weird" })).colour, DOT.gray)

// progress bars with have / need, number only while calibrating
panel = podPanel(pod())
assert.equal(panel.percent, 40)
assert.deepEqual(panel.bars.map((b) => [b.have, b.need, b.percent]), [[2, 4, 50]])
panel = podPanel(pod({ status: "calibrated", status_text: "Calibrated", progress: 100, refinement: 70, range: "front 8.0 m", requirements: [] }))
assert.equal(panel.percent, null)
assert.equal(panel.bars.length, 0)
assert.equal(panel.refinement, 70)
assert.equal(panel.showRange, true)

// the moved line, once, and the reasons with their severity
panel = podPanel(pod({ moved: true, waiting: [], reasons: [{ id: "mountChanged", text: "The pod has moved. Calibrating again.", severity: "waiting" }] }))
assert.equal(panel.lines.filter((l) => l.text === "The pod has moved. Calibrating again.").length, 1)
assert.equal(panel.moved, true)
panel = podPanel(pod({ reasons: [{ id: "tiltedDown", text: "Tilted down too far", severity: "fault" }] }))
assert.ok(panel.lines.some((l) => l.tone === "fault"))

// feature off: nothing; one pod: no "Redo both"; two pods: both
assert.equal(cardModel({ enabled: false, live: false, pods: [] }).enabled, false)
assert.equal(cardModel(doc([pod()])).both, false)
assert.equal(cardModel(doc([pod(), pod({ serial: "B2", side: "right" })])).both, true)
assert.deepEqual(cardModel(doc([pod(), pod({ serial: "B2", side: "right" })])).panels.map((p) => p.title), ["Left pod", "Right pod"])

// redo: disabled and "Redoing..." until the generation is echoed; silent after 5 s; parked without live messages
let redo = { pod: "A1", generation: "g1", state: "waiting", sentAt: 1000 }
assert.equal(podPanel(pod(), redo).redoLabel, "Redoing...")
assert.equal(podPanel(pod(), redo).redoDisabled, true)
assert.equal(podPanel(pod({ serial: "B2" }), redo).redoDisabled, false)
assert.deepEqual(redoNext(redo, doc([pod()], { resetGeneration: "g0" }), 2000), redo)
assert.equal(redoNext(redo, doc([pod()], { resetGeneration: "g1" }), 2000), null)
assert.equal(redoNext(redo, doc([pod()], { resetGeneration: "g0" }), 1000 + ECHO_TIMEOUT_MS).state, "silent")
assert.equal(redoNext(redo, doc([pod()], { live: false }), 2000).state, "parked")
assert.equal(cardModel(doc([pod()]), { ...redo, state: "parked" }).notice, WAITING_TEXT)
assert.equal(cardModel(doc([pod()]), { ...redo, state: "silent" }).notice, NO_ECHO_TEXT)
assert.equal(redoNext(null, doc([pod()]), 0), null)

// the confirm text
assert.match(confirmText("left"), /^Redo the calibration of the left pod\? Blind-spot detection on that side stops/)
assert.match(confirmText("all"), /both pods/)

console.log("sidepod calibration card: ok")

