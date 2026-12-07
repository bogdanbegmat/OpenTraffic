"""Reproduce an artist's Reset and Trace on a private copy of an imported scene."""

import ctypes
import json
import os
from pathlib import Path
import struct
import sys
import traceback

from pymxs import runtime as rt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fixtures import matrix, verify_loaded_plugin

out = Path(os.environ["CT_PROOF"])
report = {}

def run():
    dll = Path(os.environ["CT_PLUGIN"])
    rt.loadDllsFromDir(str(dll.parent), dll.name)
    assert rt.loadMaxFile(os.environ["CT_SCENE"], quiet=True, useFileUnits=True)
    api = ctypes.CDLL(str(dll))
    api.ctStatus.restype = ctypes.c_wchar_p
    verify_loaded_plugin(api, dll, report)
    rt.setCommandPanelTaskMode(rt.Name("utility"))
    assert rt.utilityPanel.openUtility(rt.OpenTraffic)
    part_class = tuple(rt.CityTraffic2Matrix3Controller.classID)
    bodies = [n for n in rt.objects if n.controller and tuple(rt.classOf(n.controller).classID) == part_class
              and n.controller.Object_Num == 0]
    assert bodies, "The test input needs an imported vehicle with a bound body."
    first = int(rt.animationRange.start.ticks) // int(rt.ticksPerFrame)
    last = int(rt.animationRange.end.ticks) // int(rt.ticksPerFrame)

    def poses():
        return [struct.pack("<12f", *(v for row in matrix(body, f) for v in row))
                for body in bodies for f in (first, last)]

    def require_surface():
        before = poses()
        assert api.ctUtilityCommand(1025) == 0 and "Pick a road surface" in api.ctStatus(), api.ctStatus()
        assert poses() == before, "Refusing Trace changed the visible body transforms."

    require_surface()
    assert api.ctUtilityCommand(1026) > 0, api.ctStatus()
    require_surface()
    rest = poses()
    ground = rt.getNodeByName(os.environ["CT_SURFACE"], exact=True)
    assert ground is not None
    assert api.ctSurface(int(ground.handle)) == 1, api.ctStatus()
    report["traced_vehicles"] = api.ctUtilityCommand(1025)
    motion = poses()
    assert report["traced_vehicles"] > 0 and motion != rest, api.ctStatus()
    assert any(a != b for a, b in zip(motion[::2], motion[1::2]))
    report["success"] = True

try:
    run()
except Exception:
    report["error"] = traceback.format_exc()
    raise
finally:
    (out / "result.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
