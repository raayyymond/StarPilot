"""Local web server of the review tool: a thin wrapper around actions.Actions.  CONTRACT.md lists the addresses.

Listens on 127.0.0.1 only, refuses other Host / Origin values, never takes a file path from a request (only ids, names and byte ranges that
actions.py checks), writes nothing into a recording folder.  Started by `cli.py gui`.
"""
import json
import mimetypes
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlsplit

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions
from actions import ReviewError

HOST = "127.0.0.1"
PORT = 8197
MAX_BODY = 64 * 1024
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8"}


def clean(v):
  """NaN / Infinity are not JSON: the page gets null."""
  if isinstance(v, float):
    return v if v - v == 0 else None
  if isinstance(v, dict):
    return {str(k): clean(x) for k, x in v.items()}
  if isinstance(v, (list, tuple)):
    return [clean(x) for x in v]
  if hasattr(v, "item"):
    return clean(v.item())
  return v


class Handler(BaseHTTPRequestHandler):
  protocol_version = "HTTP/1.1"
  server_version = "review"
  sys_version = ""
  timeout = 60

  def log_message(self, fmt, *args):
    if self.server.verbose:
      super().log_message(fmt, *args)

  # ---- answers ----
  def send(self, status, ctype, body):
    self.send_response(status)
    self.send_header("Content-Type", ctype)
    self.send_header("Content-Length", str(len(body)))
    self.send_header("Cache-Control", "no-store")
    self.send_header("X-Content-Type-Options", "nosniff")
    self.send_header("Cross-Origin-Resource-Policy", "same-origin")
    if self.close_connection:
      self.send_header("Connection", "close")
    self.end_headers()
    if self.command != "HEAD":
      self.wfile.write(body)

  def json(self, data, status=200):
    self.send(status, "application/json", json.dumps(clean(data), separators=(",", ":"), allow_nan=False).encode())

  def allowed(self):
    port = self.server.server_address[1]
    hosts = {f"{HOST}:{port}", f"localhost:{port}"}
    origin = self.headers.get("Origin")
    return self.headers.get("Host") in hosts and (origin is None or origin in {f"http://{h}" for h in hosts})

  def handle_request(self, fn):
    try:
      if not self.allowed():
        self.close_connection = True
        raise ReviewError("host or origin not allowed", 403)
      url = urlsplit(self.path)
      q = {k: v[0] for k, v in parse_qs(url.query).items()}
      fn([unquote(p) for p in url.path.split("/")[1:]], q)
    except ReviewError as ex:
      self.json({"error": str(ex)}, ex.status)
    except (ValueError, KeyError, TypeError) as ex:
      self.json({"error": f"bad request: {type(ex).__name__}: {ex}"}, 400)
    except (BrokenPipeError, ConnectionResetError):
      self.close_connection = True
    except Exception as ex:
      sys.stderr.write(f"error on {self.path.split('?')[0]}: {type(ex).__name__}: {ex}\n")
      self.json({"error": f"{type(ex).__name__}: {ex}"}, 500)

  def do_GET(self):
    self.handle_request(self.get)

  def do_HEAD(self):
    self.handle_request(self.get)

  def do_POST(self):
    self.handle_request(self.post)

  # ---- addresses ----
  def static(self, parts):
    web = os.path.realpath(self.server.web)
    rel = "/".join(parts) or "index.html"
    path = "" if "\0" in rel else os.path.realpath(os.path.join(web, rel))
    if not path.startswith(web + os.sep) or not os.path.isfile(path):
      raise ReviewError("not found", 404)
    ext = os.path.splitext(path)[1]
    with open(path, "rb") as f:
      self.send(200, TYPES.get(ext) or mimetypes.guess_type(path)[0] or "application/octet-stream", f.read())

  def rec(self, rid):
    """only a recording that an open job finished; the id is looked up, never used as a path."""
    if not self.server.actions.is_open(rid):
      raise ReviewError("recording is not open: POST /api/open first", 409)
    return rid

  def get(self, parts, q):
    a, jobs = self.server.actions, self.server.jobs
    if parts[0] != "api":
      return self.static(parts)
    match parts[1:]:
      case ["status"]:
        return self.json(a.status())
      case ["recordings"]:
        return self.json(a.recordings())
      case ["job", jid]:
        return self.json(jobs.get(jid))
      case ["rec", rid, "index"]:
        return self.json(a.index(self.rec(rid)))
      case ["rec", rid, "moments"]:
        return self.json(a.moments(self.rec(rid), int(q.get("from", 0)), int(q.get("n", 20)), q.get("run"), q.get("raw") == "1", q.get("zoom", 1)))
      case ["rec", rid, "profile"]:
        return self.json(a.profile(self.rec(rid)))
      case ["rec", rid, "video"]:
        body = a.video(self.rec(rid), q["cam"], int(q["seg"]), int(q["offset"]), int(q["length"]))
        return self.send(200, "application/octet-stream", body)
      case ["rec", rid, "frame.jpg"]:
        return self.send(200, "image/jpeg", a.frame_jpg(self.rec(rid), q["cam"], int(q["i"]), int(q.get("w", 960))))
      case ["rec", rid, "strip"]:
        t0, t1 = (float(q[k]) if q.get(k) else None for k in ("t0", "t1"))
        return self.json(a.strip(self.rec(rid), q["name"], q.get("run"), t0, t1))
      case ["rec", rid, "lead"]:
        return self.json(a.lead(self.rec(rid), q.get("run") or "auto", q.get("source", "model")))
      case _:
        raise ReviewError("not found", 404)

  def body(self):
    if (self.headers.get("Content-Type") or "").split(";")[0].strip() != "application/json":
      self.close_connection = True
      raise ReviewError("Content-Type must be application/json", 415)
    n = int(self.headers.get("Content-Length") or 0)
    if not 0 <= n <= MAX_BODY:
      self.close_connection = True
      raise ReviewError("body too large", 413)
    data = json.loads(self.rfile.read(n) or b"{}")
    if not isinstance(data, dict):
      raise ReviewError("body must be an object")
    return data

  def post(self, parts, q):
    a, jobs = self.server.actions, self.server.jobs
    b = self.body()
    match parts:
      case ["api", "folders"]:
        return self.json(a.add_folder(b["path"]))
      case ["api", "folders", "remove"]:
        return self.json(a.remove_folder(b["path"]))
      case ["api", "open"]:
        rid = str(b["id"])
        if rid not in {r["id"] for r in a.recordings()["recordings"]}:
          raise ReviewError("unknown recording", 404)
        return self.json({"job": jobs.start("open", ["open", rid], done=lambda r: a.open(rid))})
      case ["api", "job", jid, "cancel"]:
        return self.json(jobs.cancel(jid))
      case ["api", "rec", rid, "profile"]:
        return self.json(a.set_profile(self.rec(rid), b.get("values")))
      case ["api", "rec", rid, "replay"]:
        self.rec(rid)
        args = ["replay", rid]
        for key in ("comma_lanes", "edge_mask", "own_car", "own_mask"):
          args += [f"--{key.replace('_', '-')}", "on" if b.get(key, key != "edge_mask") else "off"]
        if b.get("calibration") is not None:
          e = a.opened[rid][0]
          if b["calibration"] not in a.calibrations(e):      # names only from a request, never a path
            raise ReviewError("no such calibration file", 404)
          args.append(f"--cal={b['calibration']}")
        return self.json({"job": jobs.start("replay", args)})
      case ["api", "rec", rid, "export"]:
        self.rec(rid)
        names = a.layer_names(b.get("layers"))
        run = a.run_key(rid, b.get("run"))
        fps = int(b.get("fps", 20))
        size = str(b.get("size", "1080p"))
        t0, t1 = a.check_export(rid, b["t0"], b["t1"], fps, size)
        args = ["export", rid, f"--t0={t0}", f"--t1={t1}",f"--fps={fps}", f"--layers={','.join(sorted(names))}",
                f"--run={run or 'none'}", f"--size={size}"]
        if b.get("raw"):
          args.append("--raw")
        args.append(f"--zoom={a._zoom(b.get('zoom', 1))}")
        return self.json({"job": jobs.start("export", args)})
      case ["api", "reveal"]:
        return self.json(a.reveal(b["name"]))
      case _:
        raise ReviewError("not found", 404)


class Server(ThreadingHTTPServer):
  daemon_threads = True

  def __init__(self, acts, port=PORT, web=None, verbose=False):
    self.actions, self.jobs = acts, actions.Jobs(acts.env())      # before bind: a failed bind calls server_close
    super().__init__((HOST, port), Handler)
    self.web = web or os.path.join(HERE, "web")
    self.verbose = verbose

  def server_close(self):
    self.jobs.close()
    super().server_close()
