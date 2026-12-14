"""The C++ compiler the sidepod tests build helper binaries with: $CXX if set, else the first of c++, g++, clang++ on PATH
(the comma 4 has clang++ only). Returns None when there is none."""
import os
import shlex
import shutil


def cxx_command():
  """argv prefix of the compiler (CXX may carry flags), or None."""
  env = os.environ.get("CXX", "").strip()
  if env:
    return shlex.split(env)
  for name in ("c++", "g++", "clang++"):
    path = shutil.which(name)
    if path:
      return [path]
  return None
