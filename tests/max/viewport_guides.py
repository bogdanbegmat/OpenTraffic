"""Verify road geometry in actual viewport pixels with the modifier panel closed."""
import ctypes
import json
import math
import os
from pathlib import Path
import sys
import traceback

from pymxs import runtime as rt
from PySide6.QtGui import QImage

sys.path.insert(0, str(Path(__file__).parent))
from fixtures import make_spline, make_vehicle, matrix, verify_loaded_plugin

out = Path(os.environ["CT_PROOF"])
dll = Path(os.environ["CT_PLUGIN"])
report = {"views": []}


def capture(name):
    rt.redrawViews()
    rt.windows.processPostedMessages()
    rt.completeRedraw()
    path = (out / (name + ".png")).as_posix()
    rt.execute(f'(local b=gw.getViewportDib(); b.filename="{path}"; save b; close b)')
    image = QImage(path)
    assert not image.isNull(), name
    report["views"].append(name)
    return image


def has_line(image, x, y):
    scale = image.width() / (24000 * math.tan(math.radians(21)))
    px = round(image.width()/2 + x*scale)
    py = round(image.height()/2 - y*scale)
    background = min(image.pixelColor(px+dx, py+dy).red()
                     for dx,dy in ((-9,-9),(-9,9),(9,-9),(9,9)))
    return any(image.pixelColor(px+dx, py+dy).red() > background+30
               for dx in range(-2,3) for dy in range(-2,3))


try:
    rt.loadDllsFromDir(str(dll.parent), dll.name)
    rt.CityTraffic_Road()
    lib = ctypes.CDLL(str(dll))
    lib.ctStatus.restype = ctypes.c_wchar_p
    verify_loaded_plugin(lib, dll, report)
    rt.resetMaxFile(rt.Name("noPrompt"))
    rt.units.SystemType = rt.Name("centimeters")
    rt.units.SystemScale = 1
    xyz = rt.point3
    camera = rt.freeCamera()
    camera.transform = rt.matrix3(xyz(1,0,0), xyz(0,1,0), xyz(0,0,1), xyz(0,0,12000))
    camera.fov = 42
    rt.viewport.setCamera(camera)
    if rt.viewport.numViews != 1:
        rt.execute("max tool maximize")
    rt.viewport.setCamera(camera)
    rt.execute("viewport.setGridVisibility viewport.activeViewport false")
    node = make_spline([(-3400,0,0),(0,0,0),(1600,0,0),(3050,950,0)])
    node.wirecolor = rt.color(200,200,200)
    mod = rt.CityTraffic_Road()
    rt.addModifier(node, mod)
    mod.Strip_Width = 360
    mod.Forward_Strip = 2
    mod.Backward_Strip = 1
    mod.Road_Shift = 0
    rt.clearSelection()
    normal = capture("three-lane")
    assert all(has_line(normal,-1800,y) for y in (360,0,-360,-720)), "missing lane boundary"
    assert has_line(normal,-3292,-180) and not has_line(normal,-3508,-180), "forward arrow"
    mod.reverse = True
    reverse = capture("reverse")
    assert has_line(reverse,-3508,-180) and not has_line(reverse,-3292,-180), "reversed arrow"
    assert all(has_line(reverse,-1800,y) for y in (360,0,-360,-720)), "reverse moved lane"
    mod.Strip_Width = 580
    mod.Road_Shift = 420
    shifted = capture("width-and-offset")
    assert all(has_line(shifted,-1800,y) for y in (1000,420,-160,-740)), "shifted boundary"
    mod.enabled = False
    disabled = capture("disabled")
    assert not has_line(disabled,-1800,420), "disabled road still draws"
    mod.enabled = True
    mod.Strip_Width = 360
    mod.Road_Shift = 0
    mod.reverse = False
    upper = rt.CityTraffic_Road()
    rt.addModifier(node,upper)
    upper.Strip_Width = 220
    upper.Road_Shift = 1000
    upper.Forward_Strip = 1
    upper.Backward_Strip = 0
    stacked = capture("stacked")
    assert all(has_line(stacked,-1800,y) for y in (1360,1140,1000,780,640,420,280,60)), "stack order"
    rt.hide(node)
    hidden = capture("hidden")
    assert not has_line(hidden,-1800,640), "hidden road still draws"
    rt.unhide(node)
    rt.deleteModifier(node,upper)
    side = make_spline([(350,-2080,0),(350,1940,0)])
    second = rt.CityTraffic_Road()
    rt.addModifier(side,second)
    second.Strip_Width = 250
    second.Forward_Strip = second.Backward_Strip = 1
    junction = make_spline([(-180,-700,0),(920,-700,0),(920,750,0),(-180,750,0)])
    rt.close(junction,1)
    rt.updateShape(junction)
    junction.wirecolor = rt.color(200,200,200)
    cross = rt.CityTraffic_Cross()
    rt.addModifier(junction,cross)
    rt.clearSelection()
    allowed = capture("junction-turns")
    cross.Left_Turn = cross.Right_Turn = False
    blocked = capture("junction-no-turns")
    # World-space points on the turn curves in the licensed reference viewport.
    samples = [(220,230),(95,93),(438,-23),(208,-108),(269,-265),(400,-478)]
    assert sum(has_line(allowed,*pt) and not has_line(blocked,*pt) for pt in samples)>=4, "turn curves"
    cross.Left_Turn = cross.Right_Turn = True
    upper = rt.CityTraffic_Road()
    rt.addModifier(junction,upper)
    upper.Strip_Width = 120
    upper.Road_Shift = 180
    upper.Forward_Strip = 1
    upper.Backward_Strip = 0
    mixed = capture("road-above-cross")
    assert sum(has_line(mixed,x,y) != has_line(allowed,x,y)
               for x in range(-150,900,20) for y in range(-650,700,20))>40, "upper Road ignored the Cross"
    report["traces"] = []
    for reverse_direction in (False, True):
        rt.resetMaxFile(rt.Name("noPrompt"))
        rt.frameRate = 25
        path = make_spline([(0,-15000,0),(0,15000,0)])
        road = rt.CityTraffic_Road()
        rt.addModifier(path,road)
        road.Strip_Width = 580
        road.Road_Shift = 420
        road.Forward_Strip = 1
        road.Backward_Strip = 0
        road.reverse = reverse_direction
        bodies = []
        for y in (-3000,3000):
            parts = make_vehicle(-130,y,4)
            rt.select(rt.Array(*parts))
            assert lib.ctSetup(0) > 0, lib.ctStatus()
            if reverse_direction:
                rt.selection[0].rotation = rt.quat(180,xyz(0,0,1))
            bodies.append(parts[0])
        assert lib.ctTrace(0,75,1,7) > 0, lib.ctStatus()
        for body in bodies:
            positions = [matrix(body,f)[3] for f in range(76)]
            deviation = max(abs(p[0]+130) for p in positions)
            travel = positions[-1][1]-positions[0][1]
            report["traces"].append(dict(reverse=reverse_direction, lateral_error_cm=deviation, travel_cm=travel))
            assert deviation < 1 and travel*(-1 if reverse_direction else 1) > 100, report["traces"]
    report["success"] = True
except Exception:
    report["error"] = traceback.format_exc()
    raise
finally:
    (out/"result.json").write_text(json.dumps(report,indent=2,default=str),encoding="utf-8")
