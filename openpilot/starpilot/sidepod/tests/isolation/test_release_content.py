"""The content gate of the prebuilt sidepod release (package R8, design 2.3 / 2.4 group B): an ALLOW-LIST, and for every item a test that plants it in a
release tree and requires the gate to go red (a gate that cannot fail is worthless).  The trees are miniature (temp dirs, built by the real builder in
`--dry` mode); nothing here needs a device.

Pending follow-ups (call sites in files other branches own, patches in the R8 hand-back): see PENDING.
"""
import copy
import json
import shutil
import re
import subprocess
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod import release
from openpilot.starpilot.sidepod.tests.isolation import release_rig as rig
from openpilot.starpilot.sidepod.tests.isolation.release_rig import S, git, load, make_source, write

gate = load("sidepod_gate")
POLICY = gate.load_policy()
ENV = POLICY["env"]


def codes(problems):
  return {p.split(" ")[0] for p in problems}


@pytest.fixture(scope="module")
def world(tmp_path_factory):
  base = tmp_path_factory.mktemp("r8")
  src = make_source(base / "src")
  out = base / "out"
  assert rig.build(src, out, journal=base / "journal.json") == 0
  return {"base": base, "src": src, "out": out, "journal": json.loads((base / "journal.json").read_text())}


@pytest.fixture
def tree(world, tmp_path):
  """a private copy of the built release tree (with its git repository) to plant things in"""
  dst = tmp_path / "t"
  shutil.copytree(world["out"], dst, symlinks=True)
  return dst


def check(tree_, **kw):
  return gate.check_tree(tree_, copy.deepcopy(POLICY), **kw)


# ---------------------------------------------------------------- the baseline and the real source tree
def test_the_built_dry_tree_passes_the_gate(tree):
  assert check(tree, with_receipt=True) == []


# (code, file) of every read that is still raw because the file belongs to another branch in flight (sidepod-zone: podtrackd.py, track/)
PENDING = [("ENV-UNGATED:PODTRACKD_CORE", "podtrackd.py"), ("ENV-UNGATED:PODTRACKD_PER_FRAME", "podtrackd.py"), ("ENV-UNGATED:PODTRACKD_COMP", "podtrackd.py"),
           ("ENV-UNGATED:PODTRACK_LIB", "track/native/__init__.py"),
           ("ENV-WHOLE", "podtrackd.py")]


REAL_EXTRA = ["openpilot/common/pod_isolation.py", "openpilot/system/loggerd/bootlog.cc", "SConstruct"]      # files outside the sidepod folder that our branch changes


def real_problems():
  """what a release of the real tree would contain: every sidepod file that is not stripped, plus the changed files outside the folder"""
  return gate.check_env(rig.REPO, POLICY, release_tree=True, files=gate.shipped_files(rig.REPO, POLICY), extra=REAL_EXTRA)


def test_the_real_tree_has_no_unclassified_variable_and_only_the_known_pending_reads():
  problems = real_problems()
  unknown = [p for p in problems if not any(p.startswith(c) and f in p for c, f in PENDING)]
  assert unknown == []


@pytest.mark.xfail(strict=True, reason="follow-up patches for podtrackd.py and track/native/__init__.py (other branches' files) not merged yet; "
                                       "when they are, this XPASSes: delete PENDING and this marker")
def test_the_real_tree_passes_the_environment_gate():
  assert real_problems() == []


def test_the_policy_names_every_variable_of_the_design():
  for name in ("SIDEPOD_PROC", "SIDEPOD_STOCK_ROOT", "SIDEPOD_LINK_TRANSPORT", "PODTRACKD_CORE", "PODTRACKD_PER_FRAME", "PODTRACKD_COMP", "PODTRACKD_LATENCY_BUDGET_MS"):
    assert name in ENV
  assert ENV["SIDEPOD_PROC"]["class"] == "ships"
  assert {e["class"] for e in ENV.values()} <= {"ships", "development-only", "test-only", "build-only"}


# ---------------------------------------------------------------- the scanner
def scan_names(tmp_path, py=None, cc=None):
  base = tmp_path / "sc"
  if py:
    write(base, f"{S}/mod.py", py)
  if cc:
    write(base, f"{S}/mod.cc", cc)
  return {(r.name, r.kind) for r in gate.scan_env(base, POLICY)}


@pytest.mark.parametrize("src,expect", [
  ('import os\nx = os.environ.get("SIDEPOD_A")\n', ("SIDEPOD_A", "raw")),
  ('import os\nx = os.environ["SIDEPOD_A"]\n', ("SIDEPOD_A", "raw")),
  ('import os\nx = os.getenv("SIDEPOD_A", "1")\n', ("SIDEPOD_A", "raw")),
  ('import os\nx = "SIDEPOD_A" in os.environ\n', ("SIDEPOD_A", "raw")),
  ('from os import environ\nx = environ.get("SIDEPOD_A")\n', ("SIDEPOD_A", "raw")),
  ('def f(env):\n  return env.get("SIDEPOD_A")\n', ("SIDEPOD_A", "raw")),
  ('NAME_ENV = "SIDEPOD_A"\ndef f(env):\n  return env.get(NAME_ENV)\n', ("SIDEPOD_A", "raw")),
  ('from x import dev_env\nx = dev_env("SIDEPOD_A")\n', ("SIDEPOD_A", "helper")),
  ('x = {"k": "SIDEPOD_A"}\n', ("SIDEPOD_A", "literal")),
])
def test_scanner_finds_python_reads(tmp_path, src, expect):
  assert expect in scan_names(tmp_path, py=src)


def test_scanner_finds_cxx_reads_and_resolves_the_generated_symbol(tmp_path):
  found = scan_names(tmp_path, cc='x = getenv("SIDEPOD_A"); y = getenv(pod_isolation_gen::kEnv); z = std::getenv(foo);\n')
  assert ("SIDEPOD_A", "cxx") in found and ("SIDEPOD_PROC", "cxx") in found and ("<unresolved>", "cxx") in found


def test_a_name_that_is_not_on_the_list_is_red(tree):
  write(tree, f"{S}/newthing.py", 'import os\nx = os.environ.get("SIDEPOD_BRAND_NEW")\n')
  assert "ENV-UNCLASSIFIED:SIDEPOD_BRAND_NEW" in codes(check(tree))


def test_an_unresolvable_read_is_red(tree):
  write(tree, f"{S}/newthing.py", 'import os\nx = os.environ.get(some_function())\n')
  assert any(p.startswith("ENV-UNRESOLVED") for p in check(tree))


def test_a_new_prefixed_literal_is_red_even_when_no_read_is_visible(tree):
  write(tree, f"{S}/newthing.py", 'names = ["SIDEPOD_HIDDEN_SWITCH"]\n')
  assert "ENV-UNCLASSIFIED:SIDEPOD_HIDDEN_SWITCH" in codes(check(tree))


# ---------------------------------------------------------------- one planted test per variable
DEV = sorted(n for n, e in ENV.items() if e["class"] == "development-only")
TEST_ONLY = sorted(n for n, e in ENV.items() if e["class"] == "test-only")
SHIPS = sorted(n for n, e in ENV.items() if e["class"] == "ships")


@pytest.mark.parametrize("name", DEV)
def test_development_variable_read_raw_is_red_but_through_the_helper_is_green(tree, name):
  write(tree, f"{S}/planted.py", f'import os\nx = os.environ.get("{name}")\n')
  assert f"ENV-UNGATED:{name}" in codes(check(tree))
  write(tree, f"{S}/planted.py", f'from openpilot.starpilot.sidepod.release import dev_env\nx = dev_env("{name}")\n')
  assert check(tree) == []


@pytest.mark.parametrize("name", DEV)
def test_development_variable_read_in_cxx_is_red(tree, name):
  write(tree, f"{S}/podlinkd/planted.cc", f'const char* x = getenv("{name}");\n')
  assert f"ENV-UNGATED:{name}" in codes(check(tree))


@pytest.mark.parametrize("name", DEV)
def test_development_variable_read_through_a_subscript_or_helper_in_another_function_is_red(tree, name):
  write(tree, f"{S}/planted.py", f'import os\nfrom openpilot.starpilot.sidepod.release import dev_env\ndef a():\n  return dev_env("OTHER_X")\ndef b():\n  return os.environ["{name}"]\n')
  assert f"ENV-UNGATED:{name}" in codes(check(tree))


@pytest.mark.parametrize("name", DEV)
def test_development_variable_name_inside_a_binary_is_red(tree, name):
  write(tree, f"{S}/podlinkd/podlinkd", b"\x7fELF\x00\x00" + name.encode() + b"\x00")
  assert any(p.startswith(f"BIN:{name} ") for p in check(tree))


@pytest.mark.parametrize("name", TEST_ONLY)
def test_test_only_variable_is_red_in_a_shipped_file_and_where_allowed_green(tree, name):
  write(tree, f"{S}/planted.py", f'import os\nx = os.environ.get("{name}")\n')
  assert f"ENV-TEST-ONLY:{name}" in codes(check(tree))
  (tree / S / "planted.py").unlink()
  for allowed in ENV[name].get("allowed_in", []):
    target = allowed.replace("**", "x.py") if allowed.endswith("**") else allowed
    write(tree, target, f'import os\nx = os.environ.get("{name}")\n')
  assert check(tree) == []


@pytest.mark.parametrize("name", SHIPS)
def test_a_shipping_variable_stays_green_and_the_isolation_marker_is_kept(tree, name):
  write(tree, f"{S}/planted.py", f'import os\nx = os.environ.get("{name}")\n')
  assert check(tree) == []
  assert name != "SIDEPOD_PROC" or (tree / S / "podlinkd/main.cc").read_text().count("kEnv") == 1


def test_the_isolation_marker_is_on_the_allow_list_as_shipping():
  assert ENV["SIDEPOD_PROC"]["class"] == "ships"


# ---------------------------------------------------------------- files that must not ship: one planted test per item
SAMPLES = [(item["id"], s) for item in POLICY["forbidden_paths"] for s in item["samples"]]


@pytest.mark.parametrize("item_id,sample", SAMPLES)
def test_planted_forbidden_file_is_red(tree, item_id, sample):
  write(tree, sample, "planted\n")
  assert any(p.startswith(f"PATH:{item_id} ") and sample in p for p in check(tree)), check(tree)


@pytest.mark.parametrize("item_id,sample", SAMPLES)
def test_the_builder_strips_every_forbidden_item_from_the_source(tmp_path, item_id, sample):
  src = make_source(tmp_path / "src", extra={sample: "planted\n"})
  out = tmp_path / "out"
  assert rig.build(src, out) == 0
  assert not (out / sample).exists()


def test_the_device_release_test_group_ships_and_the_other_tests_do_not(world):
  out = world["out"]
  assert (out / S / "tests/isolation/device_release/test_device_release.py").is_file()
  assert (out / S / "tests/isolation/release_markers.py").is_file() and (out / S / "tests/isolation/conftest.py").is_file()
  assert not (out / S / "tests/test_foo.py").exists() and not (out / S / "tests/isolation/helpers").exists() and not (out / S / "link/tests").exists()
  assert not (out / S / "examples").exists()


# ---------------------------------------------------------------- test ABI, experimental messages
def test_test_abi_symbol_inside_a_binary_is_red(tree):
  for token in ("PODTRACK_TEST_API", "pt_test_switch", "pt_test_leaf"):
    write(tree, f"{S}/track/native/libpodtrack.so", b"\x7fELF\x00" + token.encode() + b"\x00")
    assert any(p.startswith("BIN:") for p in check(tree)), token
    (tree / S / "track/native/libpodtrack.so").unlink()


def test_experimental_message_types_in_a_shipped_source_are_red(tree):
  write(tree, f"{S}/podlinkd/planted.cc", "int t = PL_MSG_EXPERIMENTAL_FIRST;\n")
  assert "EXPERIMENTAL" in codes(check(tree))
  assert gate.experimental_problems(rig.REPO, POLICY) == []                 # the real tree: only the definition in podlink.h names it


# ---------------------------------------------------------------- the four message-library products
@pytest.mark.parametrize("rel", rig.STALE_SO)
def test_a_stale_shared_object_tracked_in_the_source_stops_the_build(tmp_path, rel):
  """our two stale `.so` are untracked on `sidepod` (release_markers.UNTRACKED_ON_THIS_BRANCH); a tracked one is a stale-build hazard"""
  src = make_source(tmp_path / "src", extra={rel: "stale"})
  assert rig.build(src, tmp_path / "out") == 1


@pytest.mark.parametrize("rel", rig.STALE_A)
def test_the_forks_static_libraries_may_stay_tracked_and_are_not_shipped(tmp_path, rel):
  src = make_source(tmp_path / "src", extra={rel: "fork's file"})
  assert rig.build(src, tmp_path / "out") == 0
  assert not (tmp_path / "out" / rel).exists()


def test_no_message_library_product_is_in_a_dry_tree(world):
  for rel in rig.STALE:
    assert not (world["out"] / rel).exists()


@pytest.mark.parametrize("rel", ["msgq_repo/libmsgq.a", "msgq_repo/libvisionipc.a", "some/other/lib.a"])
def test_a_planted_static_library_is_red(tree, rel):
  write(tree, rel, "!<arch>\n")
  assert any(p.startswith("PRODUCT:") for p in check(tree))


def device_like(tree_):
  """add the products a device build leaves, record them in the release file"""
  for rel in POLICY["required_binaries"] + POLICY["message_library_products"]["shipped"]:
    write(tree_, rel, rig.ELF + rel.encode())
  f = tree_ / release.RELEASE_FILE
  d = json.loads(f.read_text())
  for rel in POLICY["required_binaries"] + POLICY["message_library_products"]["shipped"]:
    d["files"][rel] = release.sha256_file(tree_ / rel)
  d["built"]["mode"] = "device"
  f.write_text(json.dumps(d))
  return d


def test_a_dry_tree_fails_the_device_gate_and_a_device_like_tree_passes(tree):
  assert check(tree, device=True)                                # missing products
  device_like(tree)
  assert check(tree, device=True) == []


@pytest.mark.parametrize("rel", POLICY["message_library_products"]["shipped"])
def test_a_missing_or_foreign_shared_object_is_red(tree, rel):
  device_like(tree)
  (tree / rel).write_bytes(rig.ELF_X86)
  assert any("not an aarch64" in p for p in check(tree, device=True))
  (tree / rel).unlink()
  assert any("missing" in p for p in check(tree, device=True))


@pytest.mark.parametrize("rel", POLICY["required_binaries"])
def test_a_required_binary_missing_from_the_release_record_is_red(tree, rel):
  d = device_like(tree)
  del d["files"][rel]
  (tree / release.RELEASE_FILE).write_text(json.dumps(d))
  assert any("is not recorded" in p for p in check(tree, device=True))


# ---------------------------------------------------------------- the release record, the firmware slot, the receipt
def test_the_release_record_holds_commit_build_id_and_the_placeholder_versions(world):
  d = json.loads((world["out"] / release.RELEASE_FILE).read_text())
  assert d["source_commit"] == git(world["src"], "rev-parse", "sidepod-v0.0.1^{commit}") and d["build_id"] == "test-build" and d["release"] == "sidepod-v0.0.1"
  assert d["pod_application"]["status"] == "placeholder" and d["pod_os"]["status"] == "placeholder" and d["built"]["mode"] == "dry"
  assert f"{POLICY['firmware_dir']}/pod_versions.json" in d["files"]
  assert release.is_release(world["out"])


def test_the_release_file_is_the_switch_and_prebuilt_is_not(tree):
  (tree / release.RELEASE_FILE).unlink()
  assert any(p.startswith("REL:") for p in check(tree))
  assert (tree / "prebuilt").is_file() and not release.is_release(tree)


def test_a_missing_prebuilt_marker_is_red(tree):
  (tree / "prebuilt").unlink()
  assert any("prebuilt marker" in p for p in check(tree))


def test_a_changed_recorded_file_is_red(tree):
  write(tree, f"{POLICY['firmware_dir']}/pod_versions.json", "{}")
  assert any("is_release() is false" in p for p in check(tree))


def test_a_missing_firmware_slot_is_red(tree):
  (tree / POLICY["firmware_dir"] / "pod_versions.json").unlink()
  assert any("firmware slot" in p for p in check(tree))


def test_the_firmware_slot_holds_a_marked_placeholder(world):
  pv = json.loads((world["out"] / POLICY["firmware_dir"] / "pod_versions.json").read_text())
  assert pv["placeholder"] is True and "PLACEHOLDER" in pv["_slot"] and pv["pod_app"]["sha256"] is None


def pinned_firmware(tmp_path, size=100, corrupt=False):
  fw = tmp_path / "fw"
  bundle = b"b" * size
  write(fw, "podapp.pab", bundle)
  sha = release.sha256_file(fw / "podapp.pab")
  write(fw, "pod_versions.json", json.dumps({"pod_os": "1", "pod_app": {"version": "0.1", "build": "7", "sha256": sha if not corrupt else "0" * 64, "size": size, "needs_os": "1"}}))
  return fw


def test_a_real_bundle_is_placed_pinned_and_verified(tmp_path):
  src = make_source(tmp_path / "src")
  out = tmp_path / "out"
  assert rig.build(src, out, "--firmware-dir", str(pinned_firmware(tmp_path))) == 0
  d = json.loads((out / release.RELEASE_FILE).read_text())
  assert d["pod_application"]["status"] == "pinned" and d["pod_application"]["version"] == "0.1" and d["pod_os"]["version"] == "1"
  assert f"{POLICY['firmware_dir']}/podapp.pab" in d["files"]


def test_a_bundle_that_does_not_match_its_manifest_stops_the_build(tmp_path):
  src = make_source(tmp_path / "src")
  assert rig.build(src, tmp_path / "out", "--firmware-dir", str(pinned_firmware(tmp_path, corrupt=True))) == 1


def test_a_bundle_changed_after_the_build_is_red(tmp_path):
  src = make_source(tmp_path / "src")
  out = tmp_path / "out"
  assert rig.build(src, out, "--firmware-dir", str(pinned_firmware(tmp_path))) == 0
  assert check(out) == []
  write(out, f"{POLICY['firmware_dir']}/podapp.pab", b"c" * 100)
  assert check(out)


def test_publishing_refuses_dry_output_and_placeholders(tree):
  problems = check(tree, publish=True)
  assert any("dry mode" in p for p in problems) and any("pod_application is a placeholder" in p for p in problems) and any("pod_os is a placeholder" in p for p in problems)
  assert any("release certificate" in p for p in problems)


def test_a_blob_over_the_limit_is_red(tree):
  p = copy.deepcopy(POLICY)
  p["max_blob_bytes"] = 10
  write(tree, "openpilot/bigfile.bin", b"x" * 50)
  assert any("95 MiB" in x for x in gate.check_tree(tree, p))


def test_a_file_outside_the_receipt_inventory_is_red(tree):
  write(tree, "openpilot/untracked_new.py", "x = 1\n")
  assert any("not in the receipt" in p for p in check(tree, with_receipt=True))


def test_a_change_after_the_receipt_is_red(tree):
  write(tree, "openpilot/common/version.h", '#define COMMA_VERSION "9.9.9"\n')
  git(tree, "add", "-f", ".")
  git(tree, "commit", "-q", "-m", "tamper")
  assert any("does not match" in p for p in check(tree, with_receipt=True))


def test_the_sidepod_additions_are_inside_the_receipts_protected_inventory(tree):
  assert check(tree, with_receipt=True) == []
  rec = json.loads((tree / "prebuilt.json").read_text())
  assert rec["schema_version"] == 1 and len(rec["protected_inventory_sha256"]) == 64


# ---------------------------------------------------------------- the builder
def test_the_branch_is_one_squashed_commit_of_a_history_of_three(world):
  assert git(world["src"], "rev-list", "--count", "sidepod-v0.0.1") == "3"
  assert git(world["out"], "rev-list", "--count", "HEAD") == "1"
  assert git(world["out"], "branch", "--show-current") == "sidepod-staging"
  msg = git(world["out"], "log", "-1", "--format=%B")
  assert git(world["src"], "rev-parse", "sidepod-v0.0.1^{commit}") in msg and "test-build" in msg
  assert git(world["out"], "status", "--porcelain") == ""


def test_the_builder_never_adds_a_remote_or_pushes(world):
  assert git(world["out"], "remote") == ""
  text = (rig.TOOLS / "build_sidepod_release.py").read_text()
  assert '"push"' not in text and "'push'" not in text


def test_branch_kind_guard_refuses_the_source_branch_and_odd_names(tmp_path):
  src = make_source(tmp_path / "src")
  for branch in ("sidepod", "main", "sidepod-release2", "release", "sidepod-release"):      # the last: a dry build never takes the published name
    assert rig.build(src, tmp_path / f"o_{branch}", "--branch", branch) == 1
    assert not (tmp_path / f"o_{branch}").exists()


@pytest.mark.parametrize("tag", ["v1", "sidepod-v1", "sidepod-v0.0.1x", "HEAD", "sidepod-v9.9.9"])
def test_only_a_real_sidepod_tag_builds(tmp_path, tag):
  src = make_source(tmp_path / "src")
  b = load("build_sidepod_release")
  assert b.main(["--dry", "--source", str(src), "--tag", tag, "--out", str(tmp_path / "out")]) == 1


def test_a_nonempty_output_is_refused_and_not_touched(tmp_path):
  src = make_source(tmp_path / "src")
  write(tmp_path / "out", "keep.txt", "mine")
  assert rig.build(src, tmp_path / "out") == 1
  assert (tmp_path / "out/keep.txt").read_text() == "mine"


def test_an_output_inside_the_source_checkout_is_refused(tmp_path):
  src = make_source(tmp_path / "src")
  assert rig.build(src, src / "release_out") == 1


@pytest.mark.parametrize("rel", ["prebuilt", "sidepod_release.json", f"{POLICY['firmware_dir']}/pod_versions.json"])
def test_generated_content_on_the_source_branch_stops_the_build(tmp_path, rel):
  src = make_source(tmp_path / "src", extra={rel: "{}\n"})
  assert rig.build(src, tmp_path / "out") == 1
  assert not (tmp_path / "out.src").exists()


def test_the_real_source_branch_tracks_no_generated_content_and_no_message_library_product():
    if ".host_runtime" in rig.REPO.parts:
      pytest.skip("synced copy: its git index is not the branch's")
    files = subprocess.run(["git", "ls-files", "-z"], cwd=rig.REPO, capture_output=True, text=True).stdout.split("\0")
    assert load("build_sidepod_release").guard_source_tree(files, POLICY) == []


# ---------------------------------------------------------------- isolation: what the builder does and adds
def tree_files(root):
  return {r for r in gate.all_files(root)}


def test_the_builder_starts_only_git_and_skips_the_device_steps_in_dry_mode(world):
  assert world["journal"]["commands"] == ["git"]
  assert any("scons" in s for s in world["journal"]["skipped"])


def test_the_builder_writes_only_its_output_directory(world):
  assert sorted(p.name for p in world["base"].iterdir() if p.name not in ("src", "journal.json")) == ["out"]       # the temporary clone is gone


def test_the_builder_has_no_param_or_stock_write_in_its_source():
  text = (rig.TOOLS / "build_sidepod_release.py").read_text() + (rig.TOOLS / "sidepod_gate.py").read_text()
  for forbidden in ("Params(", "/data/params", "/data/openpilot", "/data/media", "systemctl", "process_config"):
    assert forbidden not in text, forbidden


def test_the_release_adds_only_the_known_files_and_changes_no_stock_file(world):
  src, out = tree_files(world["src"]) - {".git"}, tree_files(world["out"])
  added = out - src
  assert added == {"prebuilt", "prebuilt.json", release.RELEASE_FILE, f"{POLICY['firmware_dir']}/pod_versions.json"}
  for rel in out & src:
    assert (world["out"] / rel).read_bytes() == (world["src"] / rel).read_bytes(), rel
  removed = src - out
  assert removed == set(gate.stripped_paths(sorted(src), POLICY))
  assert not [r for r in removed if r.startswith("openpilot/system/") or r.startswith("openpilot/common/")]    # no stock file is lost


def test_the_release_starts_no_new_process_and_declares_no_param():
  """the sidepod process table is unchanged by the release: it comes from supervisor.table, which the builder does not touch."""
  text = (rig.TOOLS / "build_sidepod_release.py").read_text()
  assert "supervisor" not in text and "process_config" not in text and "PythonProcess" not in text


# ---------------------------------------------------------------- gate B: the stock updater leaves the fork's own origin alone (users install from the owner's fork)
def test_update_sources_leaves_the_forks_own_origin_alone():
  from openpilot.starpilot.software import update_sources as us
  fork = "https://github.com/some-owner/pppilot-starpilot.git"
  assert us.official_origin(fork) is None
  assert us.update_source(fork, lambda x: f"probe:{x}") == (fork, "probe:origin", False)
  for official in ("https://github.com/StarPilotHQ/StarPilot.git", "https://github.com/firestar5683/starpilot"):
    assert us.official_origin(official) is not None                # these are rewritten: a release must be installed from the fork's URL (BUILD.md)


# ---------------------------------------------------------------- review fixes: the real tree, whole-environment evasions, per-read gating, files outside the folder
def test_the_real_tree_release_scan_has_nothing_unclassified_and_only_the_pending_reads():
  """MAJOR 1: the scan of what a release of the real tree ships (device-release test group included), not of the source minus tests"""
  unknown = [p for p in real_problems() if not any(p.startswith(c) and f in p for c, f in PENDING)]
  assert unknown == []


@pytest.mark.slow
def test_a_full_dry_build_of_the_real_tree_passes_the_gate(tmp_path):
  """MAJOR 1: the real branch, built by the real builder in a scratch clone (the zone follow-ups applied, as they will be), gate green."""
  if ".host_runtime" in rig.REPO.parts or not (rig.REPO / ".git").exists():
    pytest.skip("needs the checkout's own git repository (not the ./dev synced copy)")
  head = git(rig.REPO, "rev-parse", "HEAD")
  scratch = tmp_path / "scratch"
  subprocess.run(["git", "clone", "-q", "--shared", str(rig.REPO), str(scratch)], check=True)
  git(scratch, "checkout", "-q", "--detach", head)
  load("apply_sidepod_followups").apply(scratch)
  git(scratch, "add", "-u")
  subprocess.run(["git", "-C", str(scratch), "-c", "user.name=t", "-c", "user.email=t@example.com", "commit", "-q", "--allow-empty", "-m", "followups"], check=True)
  git(scratch, "tag", "sidepod-v0.0.1")
  base = "origin/dev"                                             # the fork base of the real branch (policy fork_base_ref): ~4800 changed files are scanned
  b = load("build_sidepod_release")
  assert b.main(["--dry", "--source", str(scratch), "--tag", "sidepod-v0.0.1", "--out", str(tmp_path / "out"), "--build-id", "real-dry", "--fork-base", base]) == 0
  assert gate.check_tree(tmp_path / "out", with_receipt=True) == []


def test_the_followup_script_is_idempotent_and_makes_the_two_files_pass(tmp_path):
  for rel in ("openpilot/starpilot/sidepod/podtrackd.py", "openpilot/starpilot/sidepod/track/native/__init__.py"):
    write(tmp_path, rel, (rig.REPO / rel).read_bytes())
  f = load("apply_sidepod_followups")
  f.apply(tmp_path)
  once = {p: (tmp_path / p).read_bytes() for p in f.EDITS}
  f.apply(tmp_path)
  assert {p: (tmp_path / p).read_bytes() for p in f.EDITS} == once
  assert gate.check_env(tmp_path, POLICY, release_tree=False) == []


EVASIONS = {
  "alias": 'import os\nE = os.environ\nx = E.get("PODTRACKD_CORE")\n',
  "getattr": 'import os\nx = getattr(os, "environ").get("PODTRACKD_CORE")\n',
  "copy": 'import os\nx = os.environ.copy().get("PODTRACKD_CORE")\n',
  "dict": 'import os\nx = dict(os.environ)["PODTRACKD_CORE"]\n',
  "star": 'import os\nx = {**os.environ}\n',
  "from-import": 'from os import environ as E\nx = E.get("PODTRACKD_CORE")\n',
  "per-function": 'import os\nfrom openpilot.starpilot.sidepod.release import dev_env\ndef f():\n  a = dev_env("PODTRACKD_COMP")\n  return os.environ.get("PODTRACKD_CORE")\n',
}


@pytest.mark.parametrize("name", sorted(EVASIONS))
def test_cheap_evasions_are_red(tree, name):
  write(tree, f"{S}/planted.py", EVASIONS[name])
  assert codes(check(tree)) & {"ENV-UNGATED:PODTRACKD_CORE", "ENV-WHOLE:"} or any(p.startswith(("ENV-UNGATED:PODTRACKD_CORE", "ENV-WHOLE")) for p in check(tree)), name


def test_a_read_through_the_dev_mapping_is_green_per_read(tree):
  write(tree, f"{S}/planted.py", 'from openpilot.starpilot.sidepod.release import dev_environ\ndef f(env=None):\n  env = dev_environ() if env is None else env\n  return env.get("PODTRACKD_CORE")\n')
  assert check(tree) == []


def test_a_cython_read_is_red(tree):
  write(tree, f"{S}/track/native/fast.pyx", 'import os\nx = os.environ.get("PODTRACKD_CORE")\ny = os.environ["SIDEPOD_UNLISTED_ONE"]\n')
  c = codes(check(tree))
  assert "ENV-UNGATED:PODTRACKD_CORE" in c and "ENV-UNCLASSIFIED:SIDEPOD_UNLISTED_ONE" in c


@pytest.mark.parametrize("name", DEV)
def test_a_development_variable_read_outside_the_sidepod_folder_is_red(tree, name):
  write(tree, "openpilot/common/planted_reader.py", f'import os\nx = os.environ.get("{name}")\n')
  write(tree, "openpilot/system/loggerd/planted.cc", f'auto x = util::getenv("{name}", "d");\n')
  extra = ["openpilot/common/planted_reader.py", "openpilot/system/loggerd/planted.cc"]
  found = [p for p in check(tree, extra=extra) if p.startswith(f"ENV-UNGATED:{name} ")]
  assert len(found) == 2, found
  assert not [p for p in check(tree) if p.startswith(f"ENV-UNGATED:{name} ")]           # not listed as changed: not looked at (the builder lists them from the fork diff)


def test_outside_the_folder_only_names_of_the_policy_count_and_helpers_are_green(tree):
  write(tree, "openpilot/common/ok.py", 'import os\nx = os.environ.get("HOME")\ny = os.environ.copy()\n')
  write(tree, "openpilot/system/loggerd/ok.cc", '#include "common/sidepod_release.h"\nauto x = sidepod_release::dev_getenv("POD_LOG_ROOT", "d"); auto h = getenv("HOME");\n')
  assert check(tree, extra=["openpilot/common/ok.py", "openpilot/system/loggerd/ok.cc"]) == []


def test_the_builder_lists_the_changed_files_outside_the_folder_from_the_fork_diff(tmp_path):
  src = make_source(tmp_path / "src", late={"openpilot/common/late_reader.py": 'import os\nx = os.environ.get("POD_LOG_ROOT")\n'})
  assert rig.build(src, tmp_path / "out") == 1                         # base = the first commit: the second added the file
  src2 = make_source(tmp_path / "src2", extra={"openpilot/common/early_reader.py": 'import os\nx = os.environ.get("POD_LOG_ROOT")\n'})
  assert rig.build(src2, tmp_path / "out2") == 0                       # the same file in the base itself is the fork's: not ours to judge
  assert rig.build(make_source(tmp_path / "src3"), tmp_path / "out3", "--fork-base", "no-such-ref") == 1


def test_pod_isolation_pod_root_ignores_the_variable_in_a_release(tmp_path, monkeypatch):
  from openpilot.common import pod_isolation
  monkeypatch.setenv("POD_LOG_ROOT", "/elsewhere")
  monkeypatch.setattr(pod_isolation, "RELEASE_FILE", str(tmp_path / "sidepod_release.json"))
  assert pod_isolation.pod_root() == "/elsewhere"
  (tmp_path / "sidepod_release.json").write_text("{}")
  assert pod_isolation.pod_root() != "/elsewhere"


def test_both_pod_log_root_readers_follow_the_same_rule(tmp_path, monkeypatch):
  """the supervisor hands pod_isolation.pod_root() to podlinkd; podlog.paths reads the variable itself: they must not split"""
  from openpilot.common import pod_isolation
  from openpilot.starpilot.sidepod.podlog import paths
  monkeypatch.setenv("POD_LOG_ROOT", "/elsewhere")
  assert pod_isolation.pod_root() == paths.pod_log_root() == "/elsewhere"
  (tmp_path / "sidepod_release.json").write_text("{}")
  monkeypatch.setattr(pod_isolation, "RELEASE_FILE", str(tmp_path / "sidepod_release.json"))
  monkeypatch.setattr(release, "DEFAULT_ROOT", tmp_path)
  assert "/elsewhere" not in (pod_isolation.pod_root(), paths.pod_log_root())


def test_the_pod_log_root_in_bootlog_is_read_only_through_the_release_helper():
  text = (rig.REPO / "openpilot/system/loggerd/bootlog.cc").read_text()
  assert 'dev_getenv("POD_LOG_ROOT"' in text and 'dev_getenv("PSTORE_PATH"' in text and 'util::getenv("POD_LOG_ROOT"' not in text and 'util::getenv("PSTORE_PATH"' not in text


def test_the_release_build_compiles_the_switch_in_and_the_helper_is_inert(tmp_path):
  b = load("build_sidepod_release")
  seen = []

  class A:
    scons, jobs, panda_cert = "scons", 2, None
  b.compile_tree(tmp_path, A, lambda cmd, cwd=None, env=None, capture=False: seen.append((cmd, env)))
  assert seen[0][1]["SIDEPOD_RELEASE"] == "1"
  sc = (rig.REPO / "SConstruct").read_text()
  assert 'os.environ.get("SIDEPOD_RELEASE") == "1"' in sc and "-DSIDEPOD_RELEASE" in sc
  src = tmp_path / "t.cc"
  src.write_text('#include "common/sidepod_release.h"\n#include <cstdio>\nint main(){ printf("%s\\n", sidepod_release::dev_getenv("R8_PROBE", "unset").c_str()); }\n')
  for define, expect in (([], "set"), (["-DSIDEPOD_RELEASE"], "unset")):
    subprocess.run(["g++", "-std=c++17", *define, f"-I{rig.REPO / 'openpilot'}", str(src), "-o", str(tmp_path / "t")], check=True)
    out = subprocess.run([str(tmp_path / "t")], capture_output=True, text=True, env={"R8_PROBE": "set"}).stdout.strip()
    assert out == expect


def test_podlinkd_refuses_its_test_options_in_a_release_build(tmp_path):
  """the option table of main.cc compiled both ways (main.cc itself needs the device libraries); the daemon must route EVERY flag through it first"""
  main = (rig.REPO / S / "podlinkd/main.cc").read_text()
  first_flag = main.index('if (a == "--transport")')
  assert main.index("refused_in_release(a)") < first_flag and '#include "release_args.h"' in main
  src = tmp_path / "t.cc"
  src.write_text('#include "release_args.h"\n#include <cstdio>\nint main(int c, char**v){ for(int i=1;i<c;i++) printf("%d ", (int)podlinkd::refused_in_release(v[i])); }\n')
  # every option the parser accepts (any quoted "--x" literal in parse_args) must be classified: refused in a release, or explicitly kept
  body = main[main.index("bool parse_args("):main.index("int main(")]
  accepted = sorted(set(re.findall(r'"(--[A-Za-z0-9_-]+)"', body)))
  refused = ["--transport", "--record-dir", "--fault-write-delay-ms", "--check-prefs", "--no-realtime"]
  kept = ["--log-root", "--calibration-dir"]
  assert accepted, "no option found in parse_args: the scan is broken"
  assert sorted(refused + kept) == accepted, f"main.cc accepts an unclassified option (or lost one): {sorted(set(accepted) ^ set(refused + kept))}: add it to release_args.h or to the kept list"
  flags = refused + kept
  for define, expect in (([], " ".join("0" for _ in flags)), (["-DSIDEPOD_RELEASE"], " ".join(["1"] * len(refused) + ["0"] * len(kept)))):
    subprocess.run(["g++", "-std=c++17", *define, f"-I{rig.REPO / S / 'podlinkd'}", str(src), "-o", str(tmp_path / "t")], check=True)
    assert subprocess.run([str(tmp_path / "t"), *flags], capture_output=True, text=True).stdout.strip() == expect


def test_every_shipped_binary_must_be_aarch64(tree):
  device_like(tree)
  for rel in POLICY["required_binaries"]:
    keep = (tree / rel).read_bytes()
    (tree / rel).write_bytes(rig.ELF_X86)
    assert any(p.startswith(f"PRODUCT:{rel} is not an aarch64") for p in check(tree, device=True)), rel
    (tree / rel).write_bytes(b"#!/bin/sh\n")
    assert any(p.startswith(f"PRODUCT:{rel} is not an ELF") for p in check(tree, device=True)), rel
    (tree / rel).write_bytes(keep)
  assert check(tree, device=True) == []


def test_followup_script_is_all_or_nothing(tmp_path):
  """a missing anchor in the SECOND file must leave the first file untouched"""
  import importlib.util
  spec = importlib.util.spec_from_file_location("followups", rig.REPO / "tools/release/apply_sidepod_followups.py")
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  first, second = list(mod.EDITS)
  # the FIRST file carries ALL its anchors (so a non-atomic script would rewrite it); the SECOND has none (so the run as a whole must fail)
  text = "".join(a + "\n" for _kind, a, _b in mod.EDITS[first])
  second_ok = "".join(a + "\n" for _kind, a, _b in mod.EDITS[second])
  assert len(mod.EDITS[first]) == 5 and all(a in text for _k, a, _b in mod.EDITS[first])
  # control: with anchors in BOTH files the same script writes the first file (the check below could fail)
  good = tmp_path / "good"
  for rel, body in ((first, text), (second, second_ok)):
    (good / rel).parent.mkdir(parents=True, exist_ok=True)
    (good / rel).write_text(body)
  mod.apply(good)
  assert (good / first).read_text() != text, "control: the script did not edit a file that has all its anchors"
  bad = tmp_path / "bad"
  for rel, body in ((first, text), (second, "nothing to anchor on\n")):
    (bad / rel).parent.mkdir(parents=True, exist_ok=True)
    (bad / rel).write_text(body)
  with pytest.raises(SystemExit):
    mod.apply(bad)
  assert (bad / first).read_bytes() == text.encode()
  assert (bad / second).read_bytes() == b"nothing to anchor on\n"
