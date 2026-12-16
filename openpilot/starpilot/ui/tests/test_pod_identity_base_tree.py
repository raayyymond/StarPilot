"""The base-tree builder of test_pod_identity.py, tested on a scratch repository and a linked worktree made in a temp folder.

The old builder copied the worktree (with its `.git` FILE, which points into the git folder shared with the real repository) and ran `git checkout -f --detach`
in the copy: that moved the HEAD and index of the worktree the tests run in. This test builds the same shape (repository + linked worktree) and requires that
building the base tree leaves HEAD, branch, index/status and the shared repository untouched, and that the base tree has the base content.
"""
import os
import subprocess
from pathlib import Path

from openpilot.starpilot.ui.tests import test_pod_identity as identity

ENV = {**os.environ, "GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@example.invalid", "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@example.invalid"}


def _git(where, *args):
  return subprocess.run(["git", "-C", str(where), *args], check=True, capture_output=True, text=True, env=ENV).stdout.strip()


def _put(root, name, text):
  path = Path(root) / name
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)


def make_scratch(base):
  """repository `main` with one commit (the base), plus a linked worktree `wt` one commit further: a file modified, one added, one deleted, one renamed"""
  main, wt = base / "main", base / "wt"
  main.mkdir()
  _git(main, "init", "-q", "-b", "trunk")
  _put(main, "a.py", "a base\n")
  _put(main, "b.txt", "b base\n")
  _put(main, "sub/c.py", "c base\n")
  _put(main, ".gitignore", "*.so\nbuilt/\n")
  _git(main, "add", "a.py", "b.txt", "sub/c.py", ".gitignore")
  _git(main, "commit", "-q", "-m", "base")
  base_rev = _git(main, "rev-parse", "HEAD")
  _git(main, "worktree", "add", "-q", "-b", "feature", str(wt))
  _put(wt, "b.txt", "b feature\n")
  _put(wt, "new.py", "new feature file\n")
  (wt / "a.py").unlink()
  (wt / "sub/c.py").rename(wt / "sub/d.py")
  _git(wt, "add", "-A")
  _git(wt, "commit", "-q", "-m", "feature")
  _put(wt, "lib/native.so", "compiled in the worktree\n")   # ignored build product
  _put(wt, "built/x.bin", "ignored build output\n")
  _put(wt, "scratch.txt", "untracked\n")                    # makes `status --porcelain` non-empty
  assert (wt / ".git").is_file(), "the scratch worktree must be a LINKED worktree (a .git file), the shape the bug needs"
  return main, wt, base_rev


def check_builder(builder, base):
  """builder(scratch_dir, root, base_rev) -> tree. Fails when root's git state moved or the tree is wrong."""
  main, wt, base_rev = make_scratch(base)
  state = {"wt": (_git(wt, "rev-parse", "HEAD"), subprocess.run(["git", "-C", str(wt), "symbolic-ref", "-q", "HEAD"], capture_output=True, text=True).stdout.strip(), _git(wt, "status", "--porcelain")),
           "main": (_git(main, "rev-parse", "HEAD"), _git(main, "status", "--porcelain"))}
  tree = builder(base / "out", wt, base_rev)
  after = {"wt": (_git(wt, "rev-parse", "HEAD"), subprocess.run(["git", "-C", str(wt), "symbolic-ref", "-q", "HEAD"], capture_output=True, text=True).stdout.strip(), _git(wt, "status", "--porcelain")),
           "main": (_git(main, "rev-parse", "HEAD"), _git(main, "status", "--porcelain"))}
  assert after == state, "building the base tree moved the git state of the worktree or the shared repository"
  assert (state["wt"][1]) == "refs/heads/feature"
  # content of the base tree
  assert (tree / "a.py").read_text() == "a base\n"            # deleted by the branch: back
  assert (tree / "b.txt").read_text() == "b base\n"           # modified by the branch: base content
  assert (tree / "sub/c.py").read_text() == "c base\n"        # renamed by the branch: old name back
  assert not (tree / "new.py").exists()                       # added by the branch: gone
  assert not (tree / "sub/d.py").exists()                     # rename target: gone
  assert (tree / "lib/native.so").read_text() == "compiled in the worktree\n"   # build products stay
  assert not (tree / ".git").exists()                         # git can never run in (or move) anything through the copy


def test_base_tree_does_not_move_the_worktree_it_is_built_from(tmp_path):
  check_builder(lambda out, root, rev: identity._base_tree(out, root=root, base_rev=rev), tmp_path)
