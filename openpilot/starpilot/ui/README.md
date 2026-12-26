# StarPilot native UI

StarPilot uses separate large (C3) and compact (C4) layouts over the native
camera, model renderer and application lifecycle. The same presentation
components serve the device and Galaxy's sample layout preview.

## Hardware and physical sizing

Use these native-device baselines when designing and reviewing text, controls
and touch targets:

| Profile | OLED display | Native resolution | Density | Native pixels per mm |
| --- | --- | --- | --- | --- |
| Large (C3/3X) | 6-inch | 2160 × 1080 | Approximately 402.5 PPI, derived from the diagonal | 15.85 |
| Compact (C4) | Nominally 1.9-inch touchscreen | 536 × 240 | Published 300 PPI | 11.81 |

For compact sizing, use the published 300 PPI directly; do not derive a different
density from the rounded 1.9-inch diagonal. Convert with
`mm = native_pixels × 25.4 / PPI`. For example, a 10 mm target needs at least
159 native pixels on large or 119 on compact. These are size conversions, not
validated usability minimums.

Reviews must distinguish visible lettering, the painted control and its full
touch area. Measure lettering after profile font scaling and layout transforms;
the nominal font size is not its visible height. `BitmapFonts.vertical_ink` and
`horizontal_ink` provide the renderer's glyph bounds. Keep opposing touch actions
separated and their hit areas nonoverlapping. Check clearance against the torque
bar's maximum footprint, rather than only the output shown in one capture.

Desktop previews, Galaxy zoom and projected displays do not establish physical
size on these devices. Confirm legibility and reach at the normal windshield
mounting position on actual hardware before treating a design as validated.

## Runtime ownership

- `runtime_app.py` connects the native navigation, touch handling, camera layers
  and settings owners. It cancels pending gestures when pages change.
- `runtime_snapshot.py` projects service observations and saved preferences into
  display state. Message validity, age and drive identity remain separate from
  saved configuration.
- `shell.py` combines Home, Settings and Onroad. Renderers consume snapshots;
  input handlers emit requests to the owner responsible for the action.
- `onroad.py` composes profile-specific widgets, overlays and alerts.
  `onroad_customization.py` owns the versioned layout and color document;
  the Galaxy editor and native renderers use the same widget registry.
- Quick Select keeps its lower-left corner cue and tap/swipe entry. Three equal
  176px controls share one opaque rounded shelf, drawn above the live HUD and
  below alerts and the engagement border. Ordinary widgets keep their positions
  and normal rendering. A vertical fallback protects moved speed readings; if
  both forms conflict, the drawer stays closed and the layout editor explains why.
  Alerts and pending confirmations dismiss it immediately. Touch stays captured
  through the 150ms exit; entrance takes 200ms. Compact keeps its three-zone input.
- Reduce Quick Select motion is available for Large UI in native Appearance and Galaxy Colors
  & Layout. The optional `reduceMotion` boolean uses the existing validated layout
  document without a version bump. See [the design notes](QUICK_SELECT_DESIGN.md).
- Large UI steering wheel rotation is an opt-in widget option in Galaxy's comma
  layout editor. It is stored as a device-local sidecar, starts off by default,
  and is reset to off when restoring a portable layout backup. Saved layouts and
  backups retain the old schema so older builds can still read them.
  Only the artwork rotates, with Small UI's negative steering-angle sign; the
  background and touch target stay fixed. Missing, invalid, stale, previous-drive
  or offroad carState samples render upright. No additional service subscription
  or polling is needed. Small UI and StarPort layouts are unchanged.
- `ui_state.py` in `selfdrive/ui` follows hardwared's effective started state.
  Physical ignition remains separate. Camera reception, model filters and
  transition updates must continue when a settled opaque settings page skips
  their painting.

Preference editors do not grant driving authority. Feature owners validate
configuration changes; control consumers and native safety retain their own
checks. A speed-limit action carries the displayed decision's session and
identity, which the planner verifies before accepting it. Hiding or moving a
widget must preserve the corresponding hit target and must not hide alerts.

Shared feature contracts live with [speed limits](../speed_limits/README.md),
[conditional modes](../conditional_mode/README.md),
[lateral control](../lateral/README.md), [AOL](../aol/README.md),
[longitudinal control](../longitudinal/README.md),
[models](../models/README.md) and [Galaxy](../galaxy/README.md).

## Running and previewing

From the repository root, `./c3` and `./c4` launch the large and compact UI in
an isolated host runtime. Each accepts an optional leading build-job count.
`SP_C3_COMPILE_ONLY=1` or `SP_C4_COMPILE_ONLY=1` prepares that runtime without
opening a window. Host settings are kept in its private Params store.

For a deterministic presentation capture with supplied sample state:

```sh
./dev python -m openpilot.starpilot.ui.preview_shell \
  --profile compact \
  --font-directory openpilot/starpilot/ui/assets/fonts \
  --asset-directory openpilot/selfdrive/assets \
  --output /tmp/starpilot-ui-preview
```

Use `--profile large` for C3. `preview_typography`, `preview_home`,
`preview_settings`, `preview_device`, `preview_software` and
`preview_slc_actions` provide narrower fixtures; each exposes its arguments
with `--help`. Previews require a graphics context. They do not launch driving
services, operate a vehicle or establish device performance.

## Side-pod status (SIDEPOD)

Every surface asks one pure function, `starpilot/sidepod/calibration_display.py` (`sides`, `present`, `document`), for the
icon colour, the number and the short text of each pod. Nothing else words or colours pod status. The surfaces only read
`podLinkState`, `podCalibration` and `podTracks`; they never write to a pod service or add anything to what the device uploads.

- On every on-road surface the two pod icons are ONE paired glyph (left pod on the left) at the top centre, never in the corners:
  comma 4 50 px per half, 3X 72 px, StarPort 56 px. Each pod's percentage sits beside the pair (left pod's to its left, right pod's
  to its right). Colours: gray = enabled but not detected, yellow = calibrating / recalibrating / degraded, green = calibrated with a
  valid zone, red = unavailable until someone acts.
- Beside each half, on its outward side, a zone tile (`pod_icon.draw_zone`): nothing while the side is free, a dashed, hatched
  muted-amber plate while it cannot be vouched for ("unavailable"), a solid red tile with a car while something is there. The free
  side shows nothing; green belongs to the status icon alone. The rules and timing are in `starpilot/sidepod/zone_display.py`.
- Advisory, only with the turn signal (hazards off) at 20 mph or more while the side is unavailable: the tile brightens for 3 s
  and the 3X and StarPort show "Left/Right blind spot unavailable" / "Check mirror". No sound.
- comma 4: the widget is hidden under any alert. During the lane-change alerts (before the change, changing, blocked) the
  signalled side's tile is drawn above the arrow (under the car picture when blocked): red while occupied, amber while the side cannot be vouched for (calibrating,
  pod moved, lost, anything else), nothing while it is free or if it never had a pod. Stock alert words are never replaced.
- A side that had a pod and lost it (unplugged, no or invalid messages) reads unavailable on every screen, next to the
  gray icon, until the feature is switched off and on again (a stored pod with a set side brings it back: below); a
  side that never had a pod stays blank. A pod is followed by its serial: once its side is decided or changes, the
  side it was on before is blank again.
- At start (and when the feature is switched on) a pod with a stored calibration and a side set in `SidePodPreferences`
  counts as having been there, so switching off and on does not clear the amber of such a pod. A stored pod without a
  set side cannot be placed and is not counted. Only a calibration redo of that pod, or of all, deletes its stored
  entry; the Galaxy page does not offer one for a pod that is not connected.
- comma 4 and the StarPort stream: an icon and a percentage only (no words). The StarPort stream adds the short debug line and
  "Pod moved". comma 3X on-road: the icon, the percentage and a debug line for a yellow or red icon.
- comma 3X System page: read-only "Side pods" rows (`sidepod_owner.py`). Galaxy: the Side pods page has the calibration card and
  the only control, "Redo calibration", which writes `SidePodCalibrationReset`.
- The widget is `pod_calibration` (`onroad_pod_calibration.py`, icon in `pod_icon.py`). With the pod preference off it draws nothing,
  so the stock picture is unchanged.
- Preview: `./simui --c4 --pods working` (scenes in `tools/simhil/pods.py`; `--pods-at S --pods-hold` freezes one moment).

## Arabesque Files

The large UI's Developer panel opens Arabesque. Its dock offers Terminal and
Files; Desktop closes the active tool. Files provides touch navigation, small
UTF-8 text previews, new folders, rename, copy, move and confirmed permanent
deletion. Copy and move use a destination picker, one item at a time.

Writes are limited to Home and Data, with the running software, Params,
persistence and recording roots protected. Links and special files are
read-only; folders containing them cannot be copied. Moves require the same
filesystem; use Copy between filesystems. Text previews stop at 256 KiB.
File work requires confirmed off-road access. Closing Files cancels pending
work; an interrupted recursive deletion can already have removed some items.

## Performance diagnostics

`UI_FRAME_TIMING=1 ./c4` (or `./c3`) enables phase timing. UI Debug Mode also
shows FPS and enables timing. Slow-frame warnings separate drawing, caller
updates and presentation wall time from thread CPU time; camera, model and
other nested phases help locate the work. Nested timings overlap and must not
be added together.

Without continuous tracing, a slow-frame warning starts a bounded diagnostic
window: up to 360 slow samples over six seconds, followed by a 60-second
cooldown. The log reports per-phase medians and maxima. Frame pacing and the
`uiDebug` message schema are unchanged.

Compare the same source, assets, saved layout, input sequence and render mode
when measuring an optimization. Preserve update and input behavior as well as
pixels. Offscreen rendering and component timings exclude parts of the running
application; verify sustained performance on the device with its normal camera
and model workload.

## Assets and recovery

`startup.py` validates bundled fonts and artwork before acquiring graphics
resources. Missing or modified assets select the upstream UI and log the
reason. `STARPILOT_UI=upstream` explicitly selects that recovery presentation.
`STARPILOT_UI_DEV=1` instead fails visibly when custom assets are invalid; the
explicit upstream selection takes precedence.

`STARPILOT_UI_FONT_DIR` can point to a complete, validated Inter/Unifont bitmap
set. Sora's Home wordmark uses its bundled bitmap. Font descriptors, atlases and
artwork have source-controlled hash manifests. Keep their glyph metrics and
profile scales together; do not regenerate atlases as part of a routine build.
Close owned fonts and textures before destroying the graphics context.

The adjacent [LICENSE](LICENSE) and [asset notices](assets/README.md) retain
applicable code, font and image attribution. Hash validation establishes asset
identity, not redistribution rights.

## Numbered bookmarks

The native saved-bookmark alert includes its number, for example
`Bookmark #2 Saved`. Large and compact keep their existing alert styling;
there is no additional onroad control or setting. The shared selfdrived counter
counts `userBookmark` events from UI, wheel and projection sources, not the
accompanying `bookmarkButton` signal. Going offroad or observing a new drive
identity resets it; the next bookmark is #1. The count is atomically checkpointed
in volatile shared memory with its boot and drive identity only when a bookmark
arrives, so restarting selfdrived during the same drive preserves the sequence.
Manager startup and offroad transitions clear the
checkpoint. This is notification numbering, not an additional field in recorded
bookmark messages. If storage is unavailable, counting continues in memory and
the persistence error is logged; restart recovery is unavailable in that case.

`./dev python -m openpilot.starpilot.ui.preview_bookmarks --output /tmp/bookmark-review`
produces stills and short animations for both profiles using production widgets
and alert text. It shows #1, #2, offroad, then #1. These are deterministic sample
states without camera footage, not drive replay or hardware validation.
