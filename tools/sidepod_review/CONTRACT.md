# Review tool: server contract (G3 writes it; G4 follows it)

Base `http://127.0.0.1:<port>` (default 8197). `GET /` = `web/index.html`; `GET /<path>` = `web/<path>` (plain files).
JSON everywhere except `video` and `frame.jpg`. Errors: status 4xx/5xx with `{"error": "text"}`. POSTs need `Content-Type: application/json`.
Times `t` are seconds since time zero. `rec` and recording `id` are the same string.

## Addresses

| Address | Answer |
|---|---|
| `GET /api/status` | `{"export_dir": "...", "version": 1}` |
| `GET /api/recordings` | `{"folders": ["/mnt/c/..."], "recordings": [{"id","label","path","duration_s": n or null,"has_profile": bool,"segments": n,"notes": []}]}` |
| `POST /api/folders` `{"path": "C:\\..." or "/..."}` | same as recordings (added). `POST /api/folders/remove` `{"path"}` likewise |
| `POST /api/open` `{"id"}` | `{"job": "j1"}`; job result `{"rec": id}` |
| `GET /api/job/<id>` | `{"id","kind": "open|replay|export","state": "queued|running|done|error|cancelled","done": 0..1000,"total": 1000,"message","result": {} or null,"error": null or text}` |
| `POST /api/job/<id>/cancel` | the job |
| `GET /api/rec/<id>/index` | see below (only after an open job is done, else 409) |
| `GET /api/rec/<id>/moments?from=<moment i>&n=20&run=<key>` (`n` <= 100, `run` optional, `raw=1`: no time shift, `zoom=1..4`: top view further out) | see below |
| `GET /api/rec/<id>/video?cam=front&seg=6&offset=123&length=456` | raw HEVC Annex B bytes of the recording file (length <= 16 MiB) |
| `GET /api/rec/<id>/frame.jpg?cam=front&i=<picture i>&w=960` | JPEG, the slow picture mode |
| `GET /api/rec/<id>/strip?name=speed&run=<key>&t0=&t1=` | `{"name","title","unit","note","series": [{"label","t": [], "v": [number or null]}]}` |
| `GET /api/rec/<id>/lead?run=<key>&source=model` (or `radarState`) | `{"rows": [{"t","lead_m","p","kind","track","along","side","text"}], "summary": {}, "note"}` |
| `POST /api/rec/<id>/replay` `{"comma_lanes": true,"edge_mask": true,"own_car": true,"own_mask": true,"calibration": name or null}` | `{"job"}`; result `{"run": key}` |
| `POST /api/rec/<id>/export` `{"t0","t1","layers": ["det",...],"fps": 20 or 10,"run": key or null,"size": "1080p" or "720p","raw": bool,"zoom": 1..4}` | `{"job"}`; result `{"path","windows_path","name"}`. Before it, show: "The pictures themselves show streets, houses and perhaps number plates." |
| `GET /api/rec/<id>/profile` | `{"present": bool, "missing": [words], "values": {...}, "from"}` (values: see profile_setup.py) |
| `POST /api/rec/<id>/profile` `{"values": {...}}` | the same after saving; 400 lists what is wrong. `lens_front` / `lens_rear` / `angles_file` may be paths of `.json` files on this PC. Open the recording again afterwards |
| `POST /api/reveal` `{"name": "<export file name>"}` | `{"ok": true}` (opens Explorer: "show in folder") |

## index
```
{"id","label","duration_s","codec": "hev1.1.6.L120.B0",
 "profile": {"present": bool,"missing": [words]},
 "panes": {"front": [960,540], "rear": [960,540], "top": [497,1080]},
 "notes": ["front / rear not confirmed", ...],
 "cameras": {"front": {"title": "FRONT","width": 1920,"height": 1080,
                       "pictures": [[t, seg, offset, length, frame_id, key 0|1], ...]},  "rear": {...}},
 "moments": [[t, front picture i or null, rear picture i or null], ...],
 "layers": [{"name": "det","panes": ["front","rear"],"label": "detections","group": "Pictures","default": true}, ...],
 "events": [{"t","kind","code","text","severity"}],     kinds: fault link missing sync temp comma bookmark snapshot zone
 "spans": {"moving": [[a,b]], "missing": [[a,b,"front picture"]]},
 "strips": {"speed": {"title","unit","needs_run": false}, ...},
 "runs": [{"key","label","created","comma_lanes","edge_mask","own_car","own_mask","current": bool,"stale": "" | "other set-up" | "older code" | "other logs","stats": {}}],   newest first
 "run": key of the newest run matching default settings, or null,
 "calibrations": ["name", ...], "can_compute": "" or the reason it cannot}
```
The layer `pictures` ("camera pictures") has no commands: it switches the video itself (off = black background).
To decode one picture: take the last picture at or before it (same camera, same `seg`) with key=1, fetch `offset(key) .. offset(wanted)+length(wanted)`
in ONE video request, and feed the slices (by each picture's offset and length) to the decoder. Offsets are per segment file.

## moments
```
{"from": 0, "run": key or null, "moments": [
  {"i": 0, "t": 0.05,
   "info": {"speed": m/s or null, "zone": "occupied|free|unknown" or null, "lead": "text" or null,
            "front": {"i", "frame_id"} or null, "rear": ... },
   "messages": {"front": "no picture" or "no model output for this picture" or null, "rear": null, "top": "no tracker output" or null},
   "layers": {"det": {"front": [cmd, ...], "rear": [...]}, "tracks": {"top": [...]}},
   "refs": {"track:38": {"id": 38, "class": "car", "x": .., "y": .., "speed": .., ...}}}]}
```
All layers are always sent (toggling needs no request). Draw order = order of `index.layers`.

## Drawing commands (pane pixel coordinates of the pane sizes above; colours "#rrggbb"; `ref` = null or "track:38" / "det:front:3" / "lead:model")
```
["line",    [x0,y0,x1,y1,...], colour, width, dash or null ([on,off] px), ref]
["polygon", [x0,y0,...],       fill or null, outline or null, width, ref]
["circle",  x, y, r, colour, ref]                 filled
["text",    x, y, string, colour, size, ref]      x,y = top left; draw a 3 px black outline
["gap"]                                           nothing known here; draw nothing
```
