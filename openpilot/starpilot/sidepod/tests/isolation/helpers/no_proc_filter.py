"""sitecustomize shim for the procLog over-blocking proof (review 2, item 5a): the pod identity check answers "stock" for every process, as if the
proclogd row filter were removed. A world run with it must differ from the normal pods world by POD rows only. Put the directory of this file's
copy named sitecustomize.py first on PYTHONPATH; every Python child inherits it. Test harness only: no stock file is touched."""
from openpilot.common import pod_isolation

pod_isolation.pid_is_pod = lambda *args, **kwargs: False
