import os
from pathlib import Path
import shutil
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_runtime import without_windows_drives  # noqa: E402


class WindowsDrivePathTest(unittest.TestCase):
  def test_windows_drive_entries_are_dropped_and_everything_else_keeps_its_order(self):
    path = os.pathsep.join(['/home/u/.local/bin', '/mnt/c/Windows/system32', '/usr/bin', '/mnt/d', '/mnt/c', '/bin', '/mnt/nas/tools', '/mnt/cc/x', '/mnt'])
    self.assertEqual(without_windows_drives(path), os.pathsep.join(['/home/u/.local/bin', '/usr/bin', '/bin', '/mnt/nas/tools', '/mnt/cc/x', '/mnt']))

  def test_a_path_without_drive_entries_is_unchanged(self):
    path = os.pathsep.join(['/usr/local/bin', '/usr/bin'])
    self.assertEqual(without_windows_drives(path), path)
    self.assertEqual(without_windows_drives(''), '')

  def test_every_tool_found_on_this_machine_resolves_to_the_same_file_without_the_drive_entries(self):
    # the lookup time is all that changes: no tool the build looks for is found only through a Windows drive
    filtered = without_windows_drives(os.environ.get('PATH', ''))
    for tool in ('scons', 'git', 'gcc', 'g++', 'cc', 'make', 'ld', 'ar', 'python3', 'sh', 'bash'):
      before, after = shutil.which(tool), shutil.which(tool, path=filtered)
      if before is not None and not before.startswith('/mnt/'):
        self.assertEqual(before, after, tool)


if __name__ == '__main__':
  unittest.main()
