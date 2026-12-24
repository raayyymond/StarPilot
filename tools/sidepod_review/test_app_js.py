"""The page's bar about the calibration check (fillRuns of web/app.js): every state looks different, and none is a pass.
Runs in the same JavaScript engine as test_paint_js.py; skipped without one.

  pytest -p no:cacheprovider tools/sidepod_review/test_app_js.py
"""
import json
import os
import subprocess

import pytest

from test_paint_js import HERE, NODE

SCRIPT = r"""
const src = require("fs").readFileSync(process.argv[1], "utf8");
const from = src.indexOf("function fillRuns() {"), to = src.indexOf("\nfunction setRaw(");
const els = {};
const $ = (id) => els[id] ||= { replaceChildren() {}, append() {}, selectedOptions: [] };
function Option(text, value) { return { text, value }; }
const out = [];
for (const c of JSON.parse(process.argv[2])) {
  const S = { run: "k", idx: { runs: [{ key: "k", label: "a", current: true, ...c }], can_compute: "" } };
  new Function("$", "S", "Option", "show", src.slice(from, to) + "; fillRuns();")($, S, Option, String);
  out.push({ hidden: els.calWarn.hidden, cls: els.calWarn.className, text: els.calWarn.textContent,
             broken: els.outWarn.hidden ? "" : els.outWarn.textContent });
}
console.log(JSON.stringify(out));
"""


@pytest.mark.skipif(NODE is None, reason="no JavaScript engine on this machine")
def test_the_bar_of_each_calibration_verdict():
  cases = [dict(calcheck=v, calnote="why", stats={}) for v in ("failed", "not checked", "not enough data", "earlier version", "no gross error", "")]
  cases.append(dict(calcheck="not enough data", calnote="why", stats=dict(output_warnings=["broken"])))
  r = subprocess.run([NODE, "-e", SCRIPT, os.path.join(HERE, "web", "app.js"), json.dumps(cases)], check=True, capture_output=True,
                     text=True, timeout=60)
  failed, crashed, thin, old, clear, none, broken = json.loads(r.stdout)
  assert failed == dict(hidden=False, cls="", text="CALIBRATION CHECK FAILED for this tracker run: why", broken="")
  assert crashed == dict(hidden=False, cls="unchecked", text="CALIBRATION NOT CHECKED for this tracker run: why", broken="")
  assert thin == dict(hidden=False, cls="thin", text="CALIBRATION CHECK: NOT ENOUGH DATA (this is not a pass). why", broken="")
  assert old == dict(hidden=False, cls="unchecked", text="CALIBRATION NOT CHECKED BY THIS VERSION (this is not a pass): why", broken="")
  assert clear == dict(hidden=False, cls="quiet", text="NO GROSS ERROR FOUND; this does not certify the calibration. why", broken="")
  assert none["hidden"]                                      # no run picked
  assert broken == dict(thin, broken="broken")              # its own bar: the calibration's colour stays
