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
    assert not has_line(shifted,-1800,0), "the authored spline leaks through the active Road"
    mod.enabled = False
    disabled = capture("disabled")
    assert not has_line(disabled,-1800,420), "disabled road still draws"
    assert has_line(disabled,-1800,0), "disabling Road should show the authored spline"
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
    assert all(has_line(stacked,x,y) for x,y in ((2654,645),(2960,-104),(3006,115),(3155,-403))), \
        "upper Road lost the folded offsets at the bend"
    rt.hide(node)
    hidden = capture("hidden")
    assert not has_line(hidden,-1800,640), "hidden road still draws"
    rt.unhide(node)
    rt.deleteModifier(node,upper)
    side = make_spline([(350,-2080,0),(350,1940,0)])
    side.wirecolor = node.wirecolor
    second = rt.CityTraffic_Road()
    rt.addModifier(side,second)
    second.Strip_Width = 250
    second.Forward_Strip = second.Backward_Strip = 1
    junction = make_spline([(-180,-700,0),(920,-700,0),(920,750,0),(-180,750,0)])
    rt.close(junction,1)
    rt.updateShape(junction)
    junction.wirecolor = rt.color(200,200,200)
    cross = rt.CityTraffic_Cross()
    rt.clearSelection()
    rt.addModifier(junction,cross)
    rt.setCommandPanelTaskMode(rt.Name("modify"))
    rt.select(junction)
    rt.modPanel.setCurrentObject(cross,node=junction,ui=True)
    def check_junction_roads(label, lanes):
        image = capture(label)
        assert has_line(image,-1800,0), label
        assert all(has_line(image,-1800,y) == lanes for y in (360,-360,-720)), label
        assert has_line(image,350,1450) and has_line(image,600,1450) == lanes, label

    check_junction_roads("junction-just-added",False)
    rt.sliderTime = 1
    check_junction_roads("junction-next-frame",True)
    rt.sliderTime = 0
    check_junction_roads("junction-back-at-start",True)
    rt.deleteModifier(junction,cross)
    cross = rt.CityTraffic_Cross()
    rt.clearSelection()
    rt.addModifier(junction,cross)
    rt.select(junction)
    rt.modPanel.setCurrentObject(cross,node=junction,ui=True)
    check_junction_roads("second-junction-just-added",False)
    cross.Left_Turn = False
    check_junction_roads("junction-edited-at-start",True)
    cross.Left_Turn = True
    rt.deleteModifier(junction,cross)
    cross = rt.CityTraffic_Cross()
    rt.modPanel.addModToSelection(cross)
    check_junction_roads("junction-added-from-active-panel",True)
    rt.clearSelection()
    allowed = capture("junction-turns")
    assert not has_line(allowed,710,750), "the source polygon leaks through the active Cross"
    cross.Left_Turn = cross.Right_Turn = False
    blocked = capture("junction-no-turns")
    # World-space points on the turn curves in the licensed reference viewport.
    samples = [(220,230),(95,93),(438,-23),(208,-108),(269,-265),(400,-478)]
    assert sum(has_line(allowed,*pt) and not has_line(blocked,*pt) for pt in samples)>=4, "turn curves"
    cross.Left_Turn = cross.Right_Turn = True
    before_move = capture("cross-before-moving-road")
    side.pos = xyz(3000,0,0)
    after_move = capture("cross-after-moving-road")
    assert sum(has_line(before_move,*pt) and not has_line(after_move,*pt)
               for pt in samples)>=4, "Cross retained turns to a road moved out of the junction"
    side.pos = xyz(0,0,0)
    restored = capture("cross-road-restored")
    assert sum(has_line(restored,*pt) and not has_line(after_move,*pt)
               for pt in samples)>=4, "Cross did not reconnect to the restored road"
    upper = rt.CityTraffic_Road()
    rt.addModifier(junction,upper)
    upper.Strip_Width = 120
    upper.Road_Shift = 180
    upper.Forward_Strip = 1
    upper.Backward_Strip = 0
    mixed = capture("road-above-cross")
    assert sum(has_line(mixed,x,y) != has_line(allowed,x,y)
               for x in range(-150,900,20) for y in range(-650,700,20))>40, "upper Road ignored the Cross"
    import pymxs
    with pymxs.animate(True), pymxs.attime(5):
        mod.Strip_Width = 580
    for frame in (0,2,5,10):
        rt.sliderTime = frame
        image = capture(f"animated-width-{frame}")
        assert has_line(image,-1800,360) and not has_line(image,-1800,580), "animated viewport width"
    assert mod.Strip_Width == 580, "the viewport must preserve the authored width controller"
    rt.sliderTime = 0
    for guide_node in (node,side,junction):
        rt.hide(guide_node)
    bus = rt.BusStop()
    bus.Width, bus.Length = 400,1000
    bus.wirecolor = rt.color(200,200,200)
    for sign in (1,-1):
        bus.reverse = sign < 0
        image = capture(f"bus-approach-{sign}")
        assert all(has_line(image,sign*x,y) for x,y in ((200,900),(200,-900),(400,200),(0,1000)))
        assert not has_line(image,-sign*200,900), "bus taper on the wrong side"
    rt.hide(bus)
    parking = rt.Parking()
    parking.Width, parking.Length = 400,1000
    parking.wirecolor = rt.color(200,200,200)
    for sign in (1,-1):
        parking.Access_Angle = sign*45
        image = capture(f"parking-approach-{sign}")
        assert all(has_line(image,sign*x,y) for x,y in ((317,-783),(34,-1066)))
        assert not has_line(image,-sign*317,-783), "parking approach on the wrong side"
    parking.Access_Angle = 0
    assert not has_line(capture("parking-straight"),317,-783), "zero access angle retained the arc"
    report["traces"] = []
    for reverse_direction in (False, True):
        rt.resetMaxFile(rt.Name("noPrompt"))
        rt.frameRate = 25
        path = make_spline([(-900,-15000,0),(-900,15000,0)])
        path.pos = xyz(600,0,0)
        path.objectOffsetPos = xyz(300,0,0)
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
