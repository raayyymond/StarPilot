"""The page's painter (web/paint.js) puts every command where it says: no mirroring, no offset.  Runs paint.js in a JavaScript engine
that is already on the machine (node, or the one VS Code installs in WSL); skipped without one.

  pytest -p no:cacheprovider tools/sidepod_review/test_paint_js.py
"""
import glob
import json
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = shutil.which("node") or next(iter(sorted(glob.glob(os.path.expanduser("~/.vscode-server/bin/*/node")))), None)

SCRIPT = r"""
const Paint = new Function(require("fs").readFileSync(process.argv[1], "utf8") + "; return Paint;")();
const calls = [];
const ctx = new Proxy({}, { get: (_, k) => (...a) => calls.push([k, ...a]), set: () => true });
const cmds = [["line", [10, 20, 30, 40], "#fff", 2, null, "a"], ["polygon", [100, 100, 140, 100, 140, 130], "#f00", "#0f0", 1, "b"],
              ["circle", 200, 50, 4, "#00f", "c"], ["text", 300, 60, "hi", "#fff", 18, "d"]];
Paint.draw(ctx, [cmds], null);
const picked = [[20, 30], [130, 110], [200, 50], [302, 62], [950, 30]].map(([x, y]) => Paint.pick([cmds], x, y, 6));
console.log(JSON.stringify({ calls, picked }));
"""


@pytest.mark.skipif(NODE is None, reason="no JavaScript engine on this machine")
def test_paint_js_draws_and_picks_where_the_commands_say():
  r = subprocess.run([NODE, "-e", SCRIPT, os.path.join(HERE, "web", "paint.js")], check=True, capture_output=True, text=True, timeout=60)
  got = json.loads(r.stdout)
  where = [c for c in got["calls"] if c[0] in ("moveTo", "lineTo", "arc", "fillText")]
  assert [c[:3] for c in where if c[0] != "fillText"] == [["moveTo", 10, 20], ["lineTo", 30, 40], ["moveTo", 100, 100],
                                                        ["lineTo", 140, 100], ["lineTo", 140, 130], ["arc", 200, 50]]
  assert [c for c in where if c[0] == "fillText"] == [["fillText", "hi", 300, 60]]
  assert not [c for c in got["calls"] if c[0] in ("translate", "scale", "rotate", "transform", "setTransform")]
  assert got["picked"] == ["a", "b", "c", "d", None]
