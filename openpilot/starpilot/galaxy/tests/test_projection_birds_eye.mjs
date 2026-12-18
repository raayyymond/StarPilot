import assert from "node:assert/strict"
import { snapshot } from "./test_onroad_layout.mjs"
import { editorSnapshot, matchingPreset, presetDocument, projectionPayload } from "../web/js/projection-layout.js"
import { OnroadLayoutPage, clampBox, validDocument, validSnapshot, widgetSize } from "../web/js/onroad-layout.js"

const copy = (v) => JSON.parse(JSON.stringify(v))
const native = snapshot()
const metadata = copy(native.metadata.profiles.large)
for (const widget of Object.values(metadata.widgets)) for (const field of ["bounds", "anchorShift", "expandable"]) delete widget[field]
metadata.width = 1860
metadata.bounds.width = 1800
metadata.widgets.car_exit = { label: "Exit to car", kind: "car_exit", width: 96, height: 96, colors: {}, required: true, frontmost: true,
  default: { x: 30, y: 954, enabled: true } }
// Mirrors projection_layout.layout_metadata_for_viewport((1860, 1080))['widgets']['birds_eye'].
metadata.widgets.birds_eye = { label: "Birds-eye view", kind: "birds_eye", width: 520, height: 600, colors: {}, layer: "underlay",
  note: "Top-down view.", box: { minWidth: 240, maxWidth: 1800, minHeight: 240, maxHeight: 1020 },
  opacity: { min: 20, max: 100, default: 90 }, displayModes: ["overlay", "full"],
  default: { x: 1310, y: 290, width: 520, height: 600, enabled: true, opacity: 90, display: "overlay" } }
metadata.widgetOrder = ["birds_eye", ...(metadata.widgetOrder || Object.keys(native.metadata.profiles.large.widgets)), "car_exit"]
const widgets = Object.fromEntries(Object.entries(metadata.widgets).map(([id, widget]) => [id,
  { ...widget.default, ...(widget.resizable ? { size: widget.resizable.default } : {}) }]))
const doc = { version: 5, clock24Hour: false, canvas: { width: 1860, height: 1080 }, widgets }
const raw = { version: 1, document: doc, defaults: copy(doc), metadata,
  screen: { width: 1280, height: 720, margin_width: 0, margin_height: 0 },
  revision: "aa-birds-eye", editable: true, valid: true,
  colors: { palette: native.document.palette, widgetColors: native.document.widgetColors.large, roadColors: {} } }
const data = editorSnapshot(raw)
const profile = data.metadata.profiles.large
assert.equal(validSnapshot(data), true, "the birds-eye widget is accepted as a resizable, translucent projection widget")

const layout = data.document.layouts.large
assert.deepEqual(widgetSize(profile.widgets.birds_eye, layout.birds_eye), [520, 600])
assert.deepEqual(clampBox(profile, "birds_eye", layout.birds_eye, 9000, 100), { width: 520, height: 240 })

const full = copy(data.document)
full.layouts.large.birds_eye.display = "full"
assert.equal(validDocument(full, data.metadata), true, "full screen is a valid display choice")
assert.equal(projectionPayload({ revision: "r", document: full }, data.metadata).document.widgets.birds_eye.display, "full")
for (const bad of ["words", "icons", undefined]) {
  const broken = copy(data.document)
  if (bad === undefined) delete broken.layouts.large.birds_eye.display
  else broken.layouts.large.birds_eye.display = bad
  assert.equal(validDocument(broken, data.metadata), false, `display ${bad} is rejected`)
}

// displayModes belong to the birds-eye projection widget only.
const stray = copy(raw)
stray.metadata.widgets.car_exit.displayModes = ["overlay", "full"]
assert.equal(validSnapshot(editorSnapshot(stray)), false)
// Render HUD pieces: plain x/y/enabled widgets (projection_layout HUD_WIDGETS), accepted by the strict validators.
const hudKinds = ["render_accel_bar", "render_torque_bar", "render_signals", "render_speed", "render_clock", "render_wheel", "render_status"]
const hudSizes = { render_accel_bar: [112, 870], render_torque_bar: [1395, 112], render_signals: [1580, 260], render_speed: [450, 161],
  render_clock: [305, 67], render_wheel: [110, 156], render_status: [440, 108] }
const withHud = copy(raw)
for (const kind of hudKinds) {
  withHud.metadata.widgets[kind] = { label: kind, kind, width: hudSizes[kind][0], height: hudSizes[kind][1], colors: {}, note: "HUD piece.",
    default: { x: 140, y: 30, enabled: false } }
  withHud.document.widgets[kind] = { x: 140, y: 30, enabled: false }
}
withHud.metadata.widgetOrder = ["birds_eye", ...hudKinds, ...withHud.metadata.widgetOrder.filter(id => id !== "birds_eye")]
withHud.defaults = copy(withHud.document)
const defaultPreset = { id: "default", label: "Default StarPort", widgets: copy(withHud.document.widgets), widgetOrder: copy(withHud.metadata.widgetOrder) }
const renderWidgets = copy(withHud.document.widgets)
for (const [id, position] of Object.entries(renderWidgets)) position.enabled = ["birds_eye", "car_exit", ...hudKinds].includes(id)
renderWidgets.birds_eye.display = "full"
renderWidgets.render_torque_bar.x = 232
const renderPreset = { id: "render_sim", label: "Render sim", widgets: renderWidgets, widgetOrder: copy(withHud.metadata.widgetOrder) }
withHud.presets = [defaultPreset, renderPreset, { id: "broken" }]
const hudData = editorSnapshot(withHud)
assert.equal(Object.keys(hudData.metadata.profiles.large.widgets).length <= 32, true)
assert.equal(validSnapshot(hudData), true, "HUD widgets are ordinary projection widgets")
assert.deepEqual(hudData.presets.map(preset => preset.id), ["default", "render_sim"], "malformed presets are dropped")
// The saved document has no widgetOrder: it still matches the default preset through the metadata order.
assert.equal(matchingPreset(hudData.document, hudData.presets, hudData.metadata), "default")
const rendered = presetDocument(hudData.document, hudData.presets[1])
assert.equal(validDocument(rendered, hudData.metadata), true, "a preset draft passes the strict validator")
assert.equal(matchingPreset(rendered, hudData.presets, hudData.metadata), "render_sim")
assert.equal(rendered.blindSpotBorder, hudData.document.blindSpotBorder, "display switches stay")
assert.deepEqual(rendered.palette, hudData.document.palette)
const payload = projectionPayload({ revision: "r", document: rendered }, hudData.metadata).document
assert.equal(payload.widgets.render_speed.enabled, true)
assert.deepEqual(payload.widgetOrder, renderPreset.widgetOrder)
// Key order does not matter; any placement change is Custom.
const reordered = copy(rendered)
reordered.layouts.large.render_speed = { enabled: true, y: 30, x: 140 }
assert.equal(matchingPreset(reordered, hudData.presets, hudData.metadata), "render_sim")
const moved = copy(rendered)
moved.layouts.large.render_speed.x = 150
assert.equal(validDocument(moved, hudData.metadata), true, "a HUD widget moves like any widget")
assert.equal(matchingPreset(moved, hudData.presets, hudData.metadata), null)
const toggled = copy(rendered)
toggled.layouts.large.render_clock.enabled = false
assert.equal(matchingPreset(toggled, hudData.presets, hudData.metadata), null)
const strayField = copy(rendered)
strayField.layouts.large.render_clock.opacity = 50
assert.equal(validDocument(strayField, hudData.metadata), false, "HUD widgets carry only x, y and enabled")
assert.deepEqual(editorSnapshot(raw).presets, [], "older snapshots without presets offer none")

// The editor's Preset control: a saved preset-matching layout switches at once; unsaved or custom edits ask first.
assert.match(OnroadLayoutPage.template, /@click="requestPreset\(preset.id\)"/)
assert.match(OnroadLayoutPage.template, /currentPreset === null \? 'Custom'/)
assert.match(OnroadLayoutPage.template, /@click="confirmPreset">Use preset/)
const presetVm = (draft, dirty) => {
  const vm = { editable: true, dirty, presets: hudData.presets, recorded: null,
    state: { draft: copy(draft), drag: null, layerDrag: null, presetConfirm: null, placementError: "stale", notice: "" },
    finishColorEdit() {}, recordChange(before) { this.recorded = before } }
  vm.currentPreset = matchingPreset(vm.state.draft, hudData.presets, hudData.metadata)
  vm.applyPreset = (id) => OnroadLayoutPage.methods.applyPreset.call(vm, id)
  return vm
}
const clean = presetVm(hudData.document, false)
OnroadLayoutPage.methods.requestPreset.call(clean, "render_sim")
assert.equal(clean.state.presetConfirm, null, "no confirm when the saved layout is a preset")
assert.equal(matchingPreset(clean.state.draft, hudData.presets, hudData.metadata), "render_sim")
assert.deepEqual(clean.recorded, hudData.document, "the switch can be undone")
assert.match(clean.state.notice, /Render sim/)
assert.equal(clean.state.placementError, "")
const custom = presetVm(moved, true)
OnroadLayoutPage.methods.requestPreset.call(custom, "default")
assert.equal(custom.state.presetConfirm, "default", "custom edits ask first")
assert.deepEqual(custom.state.draft, moved)
OnroadLayoutPage.methods.cancelPreset.call(custom)
assert.equal(custom.state.presetConfirm, null)
assert.deepEqual(custom.state.draft, moved, "cancel keeps the draft")
OnroadLayoutPage.methods.requestPreset.call(custom, "default")
OnroadLayoutPage.methods.confirmPreset.call(custom)
assert.equal(matchingPreset(custom.state.draft, hudData.presets, hudData.metadata), "default")
const locked = presetVm(hudData.document, false)
locked.editable = false
OnroadLayoutPage.methods.requestPreset.call(locked, "render_sim")
assert.equal(matchingPreset(locked.state.draft, hudData.presets, hudData.metadata), "default", "nothing changes while not editable")
console.log("projection birds-eye widget ok")
