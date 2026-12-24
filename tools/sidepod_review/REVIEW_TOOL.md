# Recording review tool: how to use it

Looks at a drive recorded with the side pod: both pod cameras, what the models saw, the tracker's cars from above, and the comma's lanes and
lead for comparison. It runs on your PC only; nothing is uploaded.

## Start

In PowerShell, with `<distro>` and `<repo>` as on your PC:

    & '\\wsl.localhost\<distro>\<repo>\tools\sidepod_review\review.cmd'

or double-click `review.cmd`. A black window opens and Chrome shows the page.
**Close the black window to stop the tool.** Windows may first print "UNC paths are not supported": that is harmless.

Settings are Windows environment variables, set once (for example `setx REVIEW_PY /home/<you>/<env>/bin/python`, then a new window):

| Variable | What it is | When not set |
|---|---|---|
| `REVIEW_PY` | the WSL Python with the repository's packages | `.venv/bin/python` of the repository `review.cmd` is in |
| `REVIEW_TOOL_DIR` | the WSL path of this folder, ending in `/`; only for a copy of `review.cmd` kept outside WSL | the folder `review.cmd` is in |
| `REVIEW_DEFAULT_FOLDER` | the Windows folder listed before you have added any | `%USERPROFILE%\pod-recordings` |
| `REVIEW_DISTRO` | the WSL distribution | `Ubuntu-24.04` |

For another folder add it after the command, or press **Add folder** on the page.

## Pick a recording

The list top left. A recording is a folder made by the drive copy tool (`pod\` and `stock\` inside).

A recording that is not set up shows a yellow bar saying what is missing. Press **Set up this recording**: which side the pod is on, which
camera looks forward, the car's figures, the lens height and position, the two lens files and the mounting angles. The form is filled in from
the last recording you set up, so for the same pod on the same mounting you only check it and press Save.

**Compute** runs the tracker over the whole recording (allow up to about twice the length of the drive, the calibration check included). Without it there are no tracked cars.
Each run is kept; the **Tracker run** list switches between them. Cancel stops a run and keeps nothing of it.
A run marked **(other set-up)**, **(older code)** or **(other logs)** is not up to date: press Compute again. An exported video of it says so.

## Keys

| Key | Does |
|---|---|
| Space | play / pause |
| Left / Right | one picture back / forward |
| Shift + Left / Right | 1 second |
| Up / Down | playback speed |
| Home / End | start / end |
| `[` and `]` | start / end of the part to export |
| n / p | next / previous event |
| 1 .. 9 | switch a layer |
| f | make the pane under the mouse large |
| - / + (or the wheel over the top view, or the two buttons on it) | top view further out / closer: 1, 1.5, 2, 3 times (also `--zoom` on `frame` and `export`) |
| Esc | clear the selection |

Mouse: drag the timeline to scrub, wheel to zoom it (Shift + wheel slides), double click shows everything again. Click a car in the top view
for its figures.

## Layers and what each means

| Layer | Meaning |
|---|---|
| camera pictures | the video itself; off = overlays on black |
| lanes (pictures) | lane lines (blue) and road edges (orange) the lane model saw in this picture |
| detections | yellow shapes: the raw output of the car detector for this picture, with its score |
| tracker lanes | the tracker's smoothed lanes and road edges |
| comma leads | the comma's lead car drawn into the pod pictures |
| tracks | cars the tracker follows: number, speed, a tick for the direction. Faded = not seen right now |
| metre grid, our car | scale and your car in the top view; the yellow dot is the pod |
| what the replay filters remove | grey dashed: tracks inside your own car, and (only in runs computed with the lens-edge rule) detections at the dark rim of the lens. The rule is off by default: the comma has no such rule |
| our own car: outline and ignored boxes | thick pink: the edge of our own car as the comma computes it (`ownmask.py`); dashed: the line of our front / rear edge, beyond which nothing is ignored; dashed pink boxes "ON OUR CAR": detections the comma ignores (`--own-mask off` computes a run without the rule) |
| comma lanes (dashed white, pink) | the comma's own lane lines and road edges, for comparison |
| comma model lead | the comma model's lead car, for comparison. It is an estimate, not truth |
| radarState leads, raw radar | the comma's lead list; some cars' radar gives no points |
| raw steps | off normally. Normally tracker and comma data are moved to the exact time of the picture; on = shown as written |
| legend (export) | the explanation column in exported videos |

If the tracker was computed with the comma's lane lines as an input, the page says so: agreement of the lanes then proves nothing.
The comma camera's position (1.4 m ahead of the rear axle) is **assumed**, so lead and comma lines may be off along the road.

## Calibration self-check

Every computed run is checked against what the drive itself shows; the result is kept with the run (`stats.json`, "selfcheck"), printed by
`cli.py replay`, and can be run on its own: `cli.py selfcheck REC [--cal NAME]` (about 3 minutes; kept per calibration).

| What the page shows | Meaning | In the run's name | On exported videos |
|---|---|---|---|
| red bar, CALIBRATION CHECK FAILED | a limit below is broken | yes | yes |
| amber bar, CALIBRATION NOT CHECKED | the check itself stopped with an error: nothing is known about the calibration | yes | yes |
| amber bar, NOT CHECKED BY THIS VERSION | the run has no check, or one by an earlier version. Press **Compute** with the same settings: only the check is made again | no | yes |
| blue bar, NOT ENOUGH DATA (this is not a pass) | too little road to say; the bar gives what there was | no | yes |
| grey bar, NO GROSS ERROR FOUND | the best there is. **It does not certify the calibration** | no | yes |

There is no "passed": the check finds gross errors only.

- **Road texture**: road points must move between consecutive pictures exactly as our own travel says. It looks at up to 40 pieces of road
  (2 s of straight, steady driving, 4 picture pairs) per camera and takes the median turn each camera asks for. A camera needs 8 usable
  pieces to be cleared; 4 are enough to fail it when the median is over a limit by more than 3 of its own standard deviations.
- **Lane width**: a left pod sees our lane's left line and the next one further out. Their spacing on straight road is compared with the
  width of our own lane in the comma's model. An alarm only (allowed ratio 0.90 - 1.10).

| Limit | Value | Why |
|---|---|---|
| lean | 1.5 deg | a crowned two-way street alone reads about a degree |
| pitch | 0.4 deg | about twice the combined uncertainty of a good calibration and of the check itself |
| heading | 0.6 deg | the same, for heading |

The command line also gives the lean of the pieces that look like a flat road; it is information only and decides nothing (too few
pieces, and crowned streets get through). The limits find gross errors only. A drive with no usable road (at night, for example) says
nothing about the calibration.

Separately, a tracker step holding values that cannot be true (a tracked line more than 60 m to the side, a track more than 200 m away,
a size or speed no vehicle has, or not a number) is marked "BROKEN OUTPUT" on the top view, and a new run that has any says so in its name.

## Export a video

Mark the part with `[` and `]`, press **Export video**. The video shows the layers that are on screen. Sizes: 1920x1080, or 1280x720 "for
sharing" (under 30 MB per minute). Exporting takes longer than the clip is. Files go to
`C:\Users\<you>\Videos\pod-review\`; **Show in folder** opens it.

The video itself holds no position, VIN, device number, date or route name, and no sound; its file name holds the recording's date and
time (as the list shows them) and the tracker run's name. **The pictures themselves show streets, houses and perhaps
number plates**: look before you send one. The note you typed in the set-up form is written on the video.

## Caches

Everything the tool works out is kept inside WSL, never in the recording folder:

    \\wsl.localhost\<distro>\home\<you>\.cache\sidepod-review\

One folder per route: the set-up (`profile.json`, `cal_profile.json`, the lens files), tables read from the logs and the tracker runs.
`last_profile.json` fills in the next set-up; `folders.json` lists the folders you added.

To delete: close the tool, then delete a route's folder (you set that recording up again and Compute again) or the whole `sidepod-review`
folder. Exported videos are separate, in your Videos folder.

## When something is wrong

- "Slow picture mode": the browser cannot decode the video. Use Google Chrome with Settings > System > "Use graphics acceleration" on.
- "already running": a tool window is still open; the new start just opens the page.
- A damaged or partial recording still opens; missing parts are hatched on the timeline and the pane says "no picture".
- The same things from a command line: `cli.py --help` in the tool folder.
