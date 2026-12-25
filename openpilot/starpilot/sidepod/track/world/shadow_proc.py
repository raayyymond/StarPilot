"""'shadow' in a process of its own: the new tracker is C++, and a crash of it (segfault, abort) would otherwise end the tracker program and with it
today's output.

The parent (podtrackd) only queues the plain cycle inputs; a sender thread pickles them into the child's stdin, so the output is never waited for.
The child runs the ordinary `wiring.Wiring("shadow")` on them (comparison line, record file, error restarts) and answers one line per cycle.  A child
that ends, or takes a cycle and says nothing for `HANG_S`, switches the shadow off for the rest of this process's life; that is logged once and
today's output goes on.

The child never outlives the parent, hung or busy: the kernel kills it when the parent is gone (parent-death signal, set by the child before its
imports), the parent kills one that does not answer when it stops (`close`, which podtrackd's `main` calls on every way out), and the child's own
loop ends on end of input or when its parent id changes.  The parent-death signal is tied to the THREAD that started the child: podtrackd starts it
from its main thread.

parent -> child (stdin)  4 bytes length (little endian) + pickle: ("config", cfg, record_dir, parent pid), ("outlines", obj), ("reset",),
                         ("cycle", item without the outlines, the old output's compared fields, cycles dropped so far)
child -> parent (stdout) lines: "A" one cycle done, "L <text>" one log line"""
from collections import deque
import ctypes
import os
import pickle
import signal
import struct
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np

from openpilot.common.basedir import BASEDIR

QUEUE = 2            # C: cycles waiting to be sent; beyond that the oldest are dropped
HANG_S = 20.0        # C: a child that owes an answer this long is killed (covers its start, about a second on a PC)
CLOSE_S = 5.0        # C: at close, how long the child may take to finish and flush its record
STOP_CLOSE_S = 1.0   # C: the same when podtrackd stops (the manager kills podtrackd after 5 s)
PR_SET_PDEATHSIG = 1  # linux/prctl.h
NICE = 5             # C: the shadow gives way to the tracker that drives
HEAD = struct.Struct("<I")
MODULE = "openpilot.starpilot.sidepod.track.world.shadow_proc"
# the signal is set before the module's imports, so that a child stuck in them dies with its parent too
CHILD = [sys.executable, "-c", f"import ctypes, runpy; ctypes.CDLL(None).prctl({PR_SET_PDEATHSIG}, {int(signal.SIGKILL)}); "
                               f"runpy.run_module('{MODULE}', run_name='__main__', alter_sys=True)"]
TRACK_FIELDS = ("id", "cls", "x", "y", "heading", "length", "width", "speed")     # what the record keeps of an old track


def slim(old):
  """the part of the old core's output that the comparison and the record read."""
  return SimpleNamespace(tracks=[SimpleNamespace(**{n: getattr(k, n) for n in TRACK_FIELDS}) for k in old.tracks],
                         zones={s: SimpleNamespace(state=z.state, occupying_ids=list(z.occupying_ids), unknown_reason=z.unknown_reason)
                                for s, z in old.zones.items()})


class IsolatedShadow:
  """what podtrackd sees in place of `wiring.Wiring` in shadow mode."""
  mode = "shadow"
  thread = None

  def __init__(self, cfg=None, log=None, record_dir=None, argv=None, hang_s=HANG_S):
    self.log = log or (lambda text: None)
    self.errors, self.dropped, self.sent, self.done = 0, 0, 0, 0
    self.dead, self.closing, self.hang_s, self.since = False, False, hang_s, 0.0
    self.queue, self.wake, self._reset = deque(maxlen=QUEUE), threading.Event(), False
    self.lock = threading.Lock()
    self.proc = None
    try:
      # the child inherits our environment as it is (launch_env.sh gives PYTHONPATH and one BLAS thread); nothing is read or set here
      self.proc = subprocess.Popen(argv or CHILD, stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd=BASEDIR)
    except Exception as e:
      self._off(f"could not be started ({type(e).__name__}: {e})")
      return
    self.first = [("config", cfg, record_dir, os.getpid())]
    self.sender = threading.Thread(target=self._send, daemon=True)
    self.reader = threading.Thread(target=self._read, daemon=True)
    self.sender.start()
    self.reader.start()

  # ---------------------------------------------------------------- the calls of podtrackd (none of them waits for the child)
  def apply(self, old, frames, specs, zone, outlines, ego, t_end):
    """-> `old` itself, at once."""
    if self.dead:
      return old
    if self.sent > self.done and time.monotonic() - self.since > self.hang_s:
      self._off(f"did not answer for {self.hang_s:.0f} s")
      return old
    edges = {"left" if b.key == "EL" else "right": (np.array(b.x), np.array(b.y), np.array(b.known), np.array(b.var))
             for b in old.edges if b.key in ("EL", "ER")}
    t_ref = old.t_ref if old.t_ref is not None else t_end
    item = (frames, specs, zone, outlines, list(ego), edges, t_ref)
    if len(self.queue) == self.queue.maxlen:
      self.dropped += 1
    self.queue.append((item, slim(old)))
    self.wake.set()
    return old

  def reset(self):
    self.queue.clear()
    self._reset = True

  def wait_idle(self, timeout):
    """True when every queued cycle has been answered (tests, tools)."""
    end = time.monotonic() + timeout
    while not self.dead and (self.queue or self.sent > self.done):
      if time.monotonic() > end:
        return False
      time.sleep(0.005)
    return True

  def close(self, timeout=None):
    """end the child: it finishes what is queued and flushes its record; one that does not within `timeout` is killed."""
    if self.proc is None or self.closing:
      return
    timeout = CLOSE_S if timeout is None else timeout
    idle = not self.dead and self.wait_idle(timeout)
    self.closing = True
    self.wake.set()
    if not idle:                 # hung, busy or already off: nothing to wait for; this also frees a sender blocked on a full pipe
      self.proc.kill()
    self.sender.join(timeout)
    if self.sender.is_alive():
      self.proc.kill()
      self.sender.join(1.0)
    try:
      self.proc.stdin.close()
    except (OSError, ValueError):
      pass
    try:
      self.proc.wait(timeout)
    except subprocess.TimeoutExpired:
      self.proc.kill()
      self.proc.wait(CLOSE_S)
    self.reader.join(1.0)

  # ---------------------------------------------------------------- the two threads
  def _off(self, why):
    with self.lock:
      if self.dead or self.closing:
        return
      self.dead = True
    self.errors += 1
    self.queue.clear()
    self.log(f"podtrackd shadow tracker process {why}: shadow is off until podtrackd restarts; the published output is the old tracker's")
    if self.proc is not None:
      self.proc.kill()
    self.wake.set()

  def _write(self, message):
    data = pickle.dumps(message, pickle.HIGHEST_PROTOCOL)
    self.proc.stdin.write(HEAD.pack(len(data)) + data)
    self.proc.stdin.flush()

  def _send(self):
    outlines = None
    try:
      for message in self.first:
        self._write(message)
      while not (self.dead or self.closing):
        self.wake.wait(0.5)
        self.wake.clear()
        while self.queue and not self.dead:
          try:
            (frames, specs, zone, new_outlines, ego, edges, t_ref), old = self.queue.popleft()
          except IndexError:         # reset() cleared it between the test and the take
            break
          if self._reset:
            self._reset = False
            self._write(("reset",))
          if new_outlines is not outlines:       # sent once: the child must see one object, the front ends are kept by its identity
            outlines = new_outlines
            self._write(("outlines", outlines))
          if self.sent == self.done:
            self.since = time.monotonic()
          self.sent += 1
          self._write(("cycle", (frames, specs, zone, ego, edges, t_ref), old, self.dropped))
    except Exception as e:           # a child that is gone (broken pipe), or inputs that cannot be sent
      try:
        self.proc.wait(1.0)          # its exit status says more than the broken pipe
      except subprocess.TimeoutExpired:
        self._off(f"cannot be fed ({type(e).__name__}: {e})")

  def _read(self):
    try:
      for line in self.proc.stdout:
        if line == b"A\n":
          self.done += 1
          self.since = time.monotonic()
        elif line.startswith(b"L "):
          self.log(line[2:].decode(errors="replace").rstrip("\n"))
    except Exception as e:
      self._off(f"cannot be read ({type(e).__name__}: {e})")
      return
    try:
      status = self.proc.wait(CLOSE_S)
    except subprocess.TimeoutExpired:
      status = None
    name = signal.Signals(-status).name if status is not None and status < 0 else f"exit status {status}"
    self._off(f"ended ({name})")


# ---------------------------------------------------------------- the child
def _messages(stream):
  while True:
    head = stream.read(HEAD.size)
    if len(head) < HEAD.size:
      return
    size = HEAD.unpack(head)[0]
    data = stream.read(size)
    if len(data) < size:
      return
    yield pickle.loads(data)           # from our parent only (its own pipe)


def die_with_parent():
  """the kernel kills this process when the thread that started it ends.  (Also set by CHILD before the imports.)"""
  ctypes.CDLL(None).prctl(PR_SET_PDEATHSIG, int(signal.SIGKILL))


def main():
  die_with_parent()
  from openpilot.starpilot.sidepod.track.world.wiring import Wiring
  out = os.fdopen(os.dup(1), "w", buffering=1)
  os.dup2(2, 1)                        # stray prints must not land between the answers
  signal.signal(signal.SIGINT, signal.SIG_IGN)      # the parent ends us by closing our input
  try:
    os.nice(NICE)
  except OSError:
    pass

  def log(text):
    out.write("L " + " ".join(str(text).splitlines()) + "\n")

  messages = _messages(sys.stdin.buffer)
  first = next(messages, None)
  if first is None:                    # the parent went before it said anything
    return 0
  _, cfg, record_dir, parent = first
  wiring = Wiring("shadow", cfg=cfg, log=log, threaded=False, record_dir=record_dir)
  if wiring.pipe is None:              # the library cannot be used: said above
    return 3
  outlines = None
  for message in messages:
    if os.getppid() != parent:         # the parent is gone (the signal above may have been set too late)
      break
    if message[0] == "outlines":
      outlines = message[1]
    elif message[0] == "reset":
      wiring.reset()
    else:
      _, (frames, specs, zone, ego, edges, t_ref), old, wiring.dropped = message
      wiring.queue.append(((frames, specs, zone, outlines, ego, edges, t_ref), old))
      wiring.drain()
      out.write("A\n")
  wiring.close()
  return 0


if __name__ == "__main__":
  sys.exit(main())
