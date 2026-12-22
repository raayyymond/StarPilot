# Drive day: one camera pod

Aim: a recording that can be replayed later, with a note of what produced it. Nothing here runs the tracker or measures anything from the drive.
The comma must be running the `sidepod` software (otherwise the car's speed, turning and comma data are not recorded).

## The two commands

**Snapshot, on the comma, at the start and at the end** (from a laptop or phone that can `ssh comma`):

    ssh comma 'cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python -B -m openpilot.starpilot.sidepod.tools.drive_snapshot start'

Same command with `end` instead of `start` when the drive is over. It is safe while driving, but type it while parked.
It takes a few seconds and saves one file beside the pod recording. Lines that start with `!!` need attention.
(If the pod software runs from the side folder instead: `cd /data/sidepod-wt/src` and `PYTHONPATH=/data/sidepod-wt/src`.)

**Copy to the PC, after the drive, ignition off** (in WSL, in the repository folder):

    python3 openpilot/starpilot/sidepod/tools/drive_copy.py --dest /mnt/c/Users/<you>/drive1

It shows the sizes first, copies the pod recording, the snapshots and the car's drive logs (no comma video), checks every file and deletes nothing.
If it breaks off, run it again. `--list` shows what is on the comma without copying. Do it the same day: the comma deletes old drives on its own.

## Before the day

1. Make the sheet once (the first command with `make-sheet` instead of `start`), then fill it in on the comma: `ssh -t comma nano /data/sidepod-wt/drive_sheet.txt`.
2. Free disk space. The snapshot says how many minutes of pod data are kept. Over that, the oldest part of the drive is lost.
3. Do not touch lenses, camera screws, bezels or the IMU between lens calibration and the end of the analysis.

## On the day

Parked on level ground, normal load and tyre pressure, pod mounted:

1. Fill in the sheet: **height** (middle of each lens to the ground), **lens to the centre of the front wheel** along the car (say ahead or behind),
   lens outward from the body, side of the car, which camera looks forward (H3 or H4), enclosure version, lens files.
2. Photos from the side, front and above, with the tape in view.
3. Ignition on (the recording runs only then). Hands off, nobody getting in: **2 minutes standing**.
4. Run the `start` snapshot. **Look before driving off:**
   - `recording <name>, video files: 2` (both cameras write);
   - a connected pod, no fault, and rates near 20 Hz for both cameras;
   - the minutes kept are more than parked time plus drive;
   - no `!!` line you cannot explain (the end heights are not asked for yet).
5. Recommended, 10 minutes, still parked: marks on the ground at 2, 3.5, 5 and 8 m from the lens, in view of each camera; write their positions from the
   front wheel centre and the body side; photo and sketch.

Drive:

6. A straight road with clear painted lines for 5 minutes or more; parked cars and traffic passing on the pod's side.
7. 5 to 10 firm but normal accelerations and brakings in a straight line, and some turns.
8. Different steady speeds, about 20 to 70 km/h, 30 to 60 minutes if the disk allows. Daylight, dry.

End:

9. Level spot, 2 minutes standing with ignition on.
10. Measure the heights again, write them in the sheet, run the `end` snapshot. Do not remove or open the pod before that.
11. Ignition off, then copy to the PC. If the pod was bumped or re-seated, write down the time and measure again.
