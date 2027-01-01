"""Entry point of podoutlined under the supervisor: refuses to start without the pod marker, then runs podoutlined's own `main`."""
from openpilot.common import pod_isolation


def main():
  pod_isolation.require_pod_process("podoutlined")
  from openpilot.starpilot.sidepod import podoutlined
  podoutlined.main()


if __name__ == "__main__":
  main()
