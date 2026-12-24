# Drive day: one camera pod

Aim: a recording that can be replayed later, with a note of what produced it. Nothing here runs the tracker or measures anything from the drive.
The comma must be running the `sidepod` software (otherwise the car's speed, turning and comma data are not recorded).

## What happens by itself

The comma takes a **snapshot** (a small file noting what produced the recording) about 20 seconds after each drive's recording starts, every
10 minutes, and when the drive ends. Nothing to press or type at the car. A laptop is needed only for the sheet (can be done at home, before the
drive) and for the copy afterwards.

## The sheet and the copy

**Sheet** (once, at home): make it, then fill it in.

    ssh comma 'cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python -B -m openpilot.starpilot.sidepod.tools.drive_snapshot make-sheet'
    ssh -t comma nano /data/sidepod-wt/drive_sheet.txt

The line for turned pictures is already filled in with `none`: the cameras are not flipped on the car.
Numbers measured on the day can be noted on paper and typed in later, any time before the copy (the copy takes the sheet along).

**Copy to the PC, after the drive, ignition off** (in WSL, in the repository folder):

    python3 openpilot/starpilot/sidepod/tools/drive_copy.py --dest /mnt/c/Users/<you>/drive1

It shows the sizes first, copies the pod recording, the snapshots and the car's drive logs (no comma video), checks every file and deletes nothing.
If it breaks off, run it again. `--list` shows what is on the comma without copying. Do it the same day: the comma deletes old drives on its own.

## Before the day

1. Make and fill in the sheet (above): car side, which camera looks forward (H3 or H4), enclosure version, lens files.
2. Disk space: the pods keep up to 36 GB, taking it from old comma recordings if needed (about 30 minutes of the max preset; longer at record). Copy
   comma drives you still want first.
3. Do not touch lenses, camera screws, bezels or the IMU between lens calibration and the end of the analysis.

## On the day

Parked on level ground, normal load and tyre pressure, pod mounted:

1. Measure and note: **height** (middle of each lens to the ground), **lens to the centre of the front wheel** along the car (say ahead or behind),
   lens outward from the body.
2. Photos from the side, front and above, with the tape in view.
3. Ignition on (the recording runs only then). Hands off, nobody getting in: **2 minutes standing**.
4. Recommended, 10 minutes, still parked: marks on the ground at 2, 3.5, 5 and 8 m from the lens, in view of each camera; write their positions from the
   front wheel centre and the body side; photo and sketch.

Drive:

5. A straight road with clear painted lines for 5 minutes or more; parked cars and traffic passing on the pod's side.
6. 5 to 10 firm but normal accelerations and brakings in a straight line, and some turns.
7. Different steady speeds, about 20 to 70 km/h, 30 to 60 minutes if the disk allows. Daylight, dry.

End:

8. Level spot, 2 minutes standing with ignition on. Measure the heights again and note them. Do not remove or open the pod before that.
9. Ignition off. Later: type the end heights into the sheet and copy to the PC. If the pod was bumped or re-seated, write down the time and measure again.

## Optional: a look before driving off (needs a laptop or phone that can `ssh comma`)

Run the first command above with `start` in place of `make-sheet`. Lines that start with `!!` need attention: both cameras writing, a connected pod
with no fault, rates near 20 Hz, enough minutes kept. (If the pod software runs from the side folder, use `/data/sidepod-wt/src` in place of
`/data/openpilot`.)
