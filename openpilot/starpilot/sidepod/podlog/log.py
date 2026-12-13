"""The pod stack's logger (docs 2.2): always sends to the pod log socket (`POD_LOG_IPC`), never to `cloudlog`. Pod code that runs inside a stock
process (preferences, blindspot, the Galaxy handlers) logs here, so even there nothing reaches logmessaged. podlogd owns the socket."""
import json
import logging
import os
import socket

from openpilot.common import pod_isolation


class PodSocketHandler(logging.Handler):
  def __init__(self):
    super().__init__()
    self.pid, self.sock = None, None

  def emit(self, record):
    try:
      if self.sock is None or self.pid != os.getpid():
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.pid = os.getpid()
      line = json.dumps({"msg": record.getMessage(), "level": record.levelname, "name": record.name, "time": record.created})
      self.sock.sendto(chr(record.levelno).encode() + line.encode("utf8", "replace")[:8000], pod_isolation.pod_log_ipc())
    except OSError:
      pass                                   # podlogd is not running or busy: the line is lost, stock logging is untouched


podlog = logging.getLogger("podlog")
podlog.setLevel(logging.DEBUG)
podlog.propagate = False                     # never to the root logger / any stock handler
if not podlog.handlers:
  podlog.addHandler(PodSocketHandler())
