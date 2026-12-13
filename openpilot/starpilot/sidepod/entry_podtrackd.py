"""Entry point of podtrackd under the supervisor: refuses to start without the pod marker, then runs podtrackd's own `main`.
(podtrackd.py itself belongs to the tracker work; the marker check lives here so it needs no edit there.)"""
from openpilot.common import pod_isolation


def main():
  pod_isolation.require_pod_process("podtrackd")
  from openpilot.starpilot.sidepod import podtrackd
  podtrackd.main()


if __name__ == "__main__":
  main()
