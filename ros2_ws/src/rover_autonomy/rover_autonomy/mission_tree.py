"""In-process binding to the same BT.CPP major version used by Nav2 Humble."""
import ctypes
import os
from pathlib import Path
import sys


LEAF = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_char_p, ctypes.c_char_p)
NAMES = ctypes.POINTER(ctypes.c_char_p)


class MissionTree:
    def __init__(self, xml, library, conditions, actions, run_leaf):
        self.library = lib = ctypes.CDLL(os.fspath(library))
        lib.rover_mission_tree_create.argtypes = (ctypes.c_char_p, LEAF, NAMES, NAMES)
        lib.rover_mission_tree_create.restype = ctypes.c_void_p
        lib.rover_mission_tree_tick.argtypes = (ctypes.c_void_p,)
        lib.rover_mission_tree_tick.restype = ctypes.c_int
        lib.rover_mission_tree_error.argtypes = ()
        lib.rover_mission_tree_error.restype = ctypes.c_char_p
        lib.rover_mission_tree_destroy.argtypes = (ctypes.c_void_p,)
        lib.rover_mission_tree_destroy.restype = None
        self.error = None

        @LEAF
        def leaf(node_id, name):
            try:
                return int(run_leaf(node_id.decode(), name.decode()))
            except BaseException as error:
                # ctypes cannot propagate exceptions through C++ stack frames.
                self.error = error
                return -1

        self.leaf = leaf
        self.handle = lib.rover_mission_tree_create(
            os.fsencode(xml), leaf, self._names(conditions), self._names(actions))
        if not self.handle:
            raise RuntimeError(lib.rover_mission_tree_error().decode())

    @staticmethod
    def _names(names):
        return (ctypes.c_char_p * (len(names) + 1))(*(name.encode() for name in names), None)

    def tick(self):
        if not self.handle:
            raise RuntimeError("Mission tree is closed")
        status = self.library.rover_mission_tree_tick(self.handle)
        if self.error is not None:
            error, self.error = self.error, None
            raise error
        if status < 0:
            raise RuntimeError(self.library.rover_mission_tree_error().decode())
        return bool(status)

    def close(self):
        if self.handle:
            self.library.rover_mission_tree_destroy(self.handle)
            self.handle = None


def installed_tree_paths():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    prefix = Path(get_package_prefix("rover_mission_bt"))
    library = (prefix / "bin" / "rover_mission_bt.dll" if sys.platform == "win32"
               else prefix / "lib" / "librover_mission_bt.so")
    tree = Path(get_package_share_directory("rover_autonomy")) / "behavior_trees" / "mission.xml"
    return tree, library
