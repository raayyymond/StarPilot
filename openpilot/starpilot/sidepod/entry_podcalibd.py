"""Entry point of podcalibd under the supervisor: refuses to start without the pod marker, then runs podcalibd's own `main`."""
from openpilot.common import pod_isolation


def main():
  pod_isolation.require_pod_process("podcalibd")
  from openpilot.starpilot.sidepod import podcalibd
  podcalibd.main()


if __name__ == "__main__":
  main()
