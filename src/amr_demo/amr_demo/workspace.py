"""Locate the colcon workspace root (the directory that holds maps/ and src/)."""
import os

from ament_index_python.packages import get_package_prefix


def workspace_root():
    """Return the workspace root: $AMR_WS if set, else found from the install prefix.

    amr_demo is installed in <ws>/install/amr_demo (or <ws>/install with --merge-install),
    so walking up from the prefix finds the clone wherever it lives on disk.
    """
    if os.environ.get('AMR_WS'):
        return os.path.abspath(os.path.expanduser(os.environ['AMR_WS']))
    path = get_package_prefix('amr_demo')
    while True:
        if os.path.isdir(os.path.join(path, 'maps')) and os.path.isdir(os.path.join(path, 'src')):
            return path
        parent = os.path.dirname(path)
        if parent == path:
            return os.getcwd()
        path = parent
