"""Verify the standalone DLO's bake on a disposable scene in Max 2027."""
import ctypes
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback

import pymxs
from pymxs import runtime as rt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fixtures import diff, make_spline, make_vehicle, matrix

out = Path(os.environ["CT_PROOF"])
report = {}
# IDs from the SDK's plugapi.h. Their display names are localized.
PRS = (0x2005, 0)
LINEAR_TRACKS = [(0x2002, 0), (0x2003, 0), (0x2004, 0)]
SMOOTH_TRACKS = [(0x2008, 0), (0x2009, 0), (0x2010, 0)]


def stage(name):
    report["stage"] = name
    (out / "result.json").write_text(json.dumps(report, indent=2, default=str), encoding="utf-8")


def handle(node):
    return int(node.handle)


def node_for(value):
    node = rt.maxOps.getNodeByHandle(value)
    assert node and handle(node) == value, value
    return node


def scene_index():
    return {handle(node): str(node.name) for node in rt.objects}


def selection_handles():
    return {handle(node) for node in rt.selection}


def undo_state():
    hold = rt.theHold
    return {
        "undo_names": [str(name) for name in hold.GetUndoNames()],
        "redo_names": [str(name) for name in hold.GetRedoNames()],
        "put_count": int(hold.GetGlobalPutCount()),
        "holding": bool(hold.Holding()),
        "suspended": bool(hold.IsSuspended()),
        "disabled": bool(rt.isUndoDisabled()),
    }


def key_times(controller):
    return [int(rt.getKeyTime(controller, i).frame) for i in range(1, rt.numKeys(controller) + 1)]


def class_id(controller):
    return tuple(int(part) for part in rt.classOf(controller).classID)


def transform_tracks(node):
    prs = node.controller
    diagnostic = []
    report["last_track_probe"] = {"node": str(node.name), "prs": repr(prs), "channels": diagnostic}
    tracks = []
    for index, channel in enumerate(("position", "rotation", "scale"), 1):
        entry = {"channel": channel}
        diagnostic.append(entry)
        sub = rt.getSubAnim(prs, index)
        entry["subanim"] = repr(sub)
        try:
            track = sub.controller
            entry["subanim_controller"] = repr(track)
            entry["subanim_class"] = repr(rt.classOf(track))
            entry["class_id"] = class_id(track)
        except (AttributeError, RuntimeError) as error:
            entry["subanim_error"] = str(error)
            track = rt.getProperty(prs, rt.Name(channel))
            entry["prs_property"] = repr(track)
            entry["prs_property_class"] = repr(rt.classOf(track))
            entry["class_id"] = class_id(track)
        tracks.append(track)
    return tracks


def copy_group():
    selected = list(rt.selection)
    heads = [node for node in selected if rt.isGroupHead(node)]
    assert len(heads) == 1, [node.name for node in selected]
    return heads[0]


def bounds(node, frame):
    with pymxs.attime(frame):
        return [(point.x, point.y, point.z) for point in rt.nodeGetBoundingBox(node, rt.matrix3(1))]


def bake_proof():
    stage("load the native DLO")
    dll = Path(os.environ.get("CT_INSTALLED", out / "plugins" / "CityTraffic.dlo"))
    if "CT_INSTALLED" not in os.environ:
        rt.loadDllsFromDir(str(dll.parent), dll.name)
    lib = ctypes.CDLL(str(dll))
    lib.ctStatus.restype = ctypes.c_wchar_p
    lib.ctTrace.argtypes = [ctypes.c_int] * 3 + [ctypes.c_uint]
    lib.ctBake.argtypes = [ctypes.c_int] * 5 + [ctypes.c_wchar_p]
    report["max_version"] = list(rt.maxVersion())
    assert report["max_version"][0] == 29000
    rt.units.SystemType = rt.Name("centimeters")
    rt.units.SystemScale = 1
    rt.frameRate = 25
    rt.animationRange = rt.interval(-14, 34)

    stage("trace a six-wheel vehicle over a tilted surface")
    tilt = 3
    slope = math.tan(math.radians(tilt))
    floor = rt.Plane(name="Bake terrain", width=6500, length=28000)
    floor.rotation = rt.eulerAngles(tilt, 0, 0)
    assert lib.ctSurface(handle(floor)), lib.ctStatus()
    road = make_spline([(0, y, slope * y) for y in (-10000, 0, 10000)])
    mod = rt.CityTraffic_Road()
    mod.Strip_Width = 350
    rt.addModifier(road, mod)
    parts = make_vehicle(175, -3000, 6)
    for node in parts:
        node.pos = node.pos + rt.point3(0, 0, -3000 * slope)
    parts[0].material = rt.StandardMaterial(name="Bake proof paint")
    rt.select(rt.Array(*parts))
    assert lib.ctSetup(1), lib.ctStatus()
    rig = rt.selection[0]
    rig.Max_Speed = 30
    assert lib.ctTrace(-14, 34, 2, 7) == 1, lib.ctStatus()
    assert abs(matrix(parts[0], 24)[3][2] - matrix(parts[0], -10)[3][2]) > 1
    assert max(diff(matrix(node, -10), matrix(node, 24)) for node in parts[1:]) > 1

    stage("make a parented geometry specimen and name collisions")
    parent = rt.Dummy(name="Animated proof parent")
    specimen = rt.Box(name="Scaled geometry", width=28, length=50, height=23)
    specimen.parent = parent
    specimen.objectOffsetPos = rt.point3(-9, 3, 5)
    specimen.objectOffsetRot = rt.quat(19, rt.point3(1, 0, 0))
    with pymxs.animate(True):
        for frame, x, spin, stretch, width in (
            (-9, 8, 24, (1.4, .55, 1.1), 18),
            (19, 46, 67, (.7, 1.45, .8), 68),
        ):
            with pymxs.attime(frame):
                parent.pos = rt.point3(x, x / 2, 19)
                parent.rotation = rt.eulerAngles(9, 21, spin)
                parent.scale = rt.point3(*stretch)
                specimen.rotation = rt.eulerAngles(27, -13, 16)
                specimen.scale = rt.point3(.8, 1.35, 1.15)
                specimen.width = width
    sentinels = [rt.Dummy(name="Proof Bake"), rt.Dummy(name=f"{parts[0].name}_baked")]
    sources = parts + [floor, specimen]
    originals = [handle(node) for node in sources]
    sentinels = [handle(node) for node in sentinels]
    rig_id, parent_id = handle(rig), handle(parent)
    frames = list(range(-9, 21, 4))
    chosen_slider = 3
    rt.sliderTime = chosen_slider
    rt.select(rt.Array(*sources, rig, parent))
    calibration = out / "Bake original calibration.max"
    stage("save and reopen the original calibration")
    assert rt.saveMaxFile(str(calibration), quiet=True)
    assert rt.loadMaxFile(str(calibration), quiet=True, useFileUnits=True)
    sources = [node_for(value) for value in originals]
    parts = sources[:7]
    floor, specimen = sources[7:]
    rig, parent = node_for(rig_id), node_for(parent_id)
    rt.sliderTime = chosen_slider
    rt.select(rt.Array(*sources, rig, parent))
    scene_before = scene_index()
    old_parents = [handle(node.parent) if node.parent else None for node in sources]
    old = [[matrix(node, frame) for frame in frames] for node in sources]
    old_bounds = bounds(specimen, chosen_slider)
    selected_before = selection_handles()

    yield
    report["undo"] = {"before_bake": undo_state()}
    stage("bake a custom frame range with linear PRS keys")
    assert lib.ctBake(0, -9, 20, 4, 1, "Proof Bake") == 9, lib.ctStatus()
    report["undo"]["after_bake"] = undo_state()
    group = copy_group()
    group_handle = handle(group)
    assert group.name.startswith("Proof Bake") and group.name != node_for(sentinels[0]).name
    copies = [
        next(node for node in group.children if node.name.startswith(f"{source.name}_baked"))
        for source in sources
    ]
    assert len(list(group.children)) == len(copies) == 9
    assert len({node.name for node in copies}) == len(copies)
    assert copies[0].name != node_for(sentinels[1]).name
    copy_handles = [handle(node) for node in copies]
    assert set(copy_handles + [group_handle]).isdisjoint(scene_before)
    assert sorted(handle(node.parent) for node in copies) == [group_handle] * len(sources)

    peak_error = 0
    for node, geometry, expected in zip(copies, sources, old):
        assert class_id(node.controller) == PRS, rt.classOf(node.controller)
        assert node.renderable and node.material == geometry.material
        tracks = transform_tracks(node)
        actual_classes = [class_id(track) for track in tracks]
        assert actual_classes == LINEAR_TRACKS, actual_classes
        actual_times = [key_times(track) for track in tracks]
        assert actual_times == [frames] * 3, actual_times
        peak_error = max(peak_error, *(diff(matrix(node, frame), pose) for frame, pose in zip(frames, expected)))
        midpoint = (frames[0] + frames[1]) / 2
        assert math.dist(matrix(node, midpoint)[3], [(a+b)*.5 for a,b in zip(expected[0][3], expected[1][3])]) < .02
    assert peak_error < .025, peak_error
    assert diff(bounds(copies[-1], chosen_slider), old_bounds) < .025
    assert diff(bounds(copies[-1], 19), bounds(specimen, 19)) > 1
    assert [handle(node.parent) if node.parent else None for node in sources] == old_parents
    assert [handle(node) for node in sources] == originals
    source_class = tuple(int(part) for part in rt.CityTraffic2Matrix3Controller.classID)
    assert all(class_id(node.controller) == source_class for node in parts)
    assert max(diff(matrix(node, frame), expected)
               for node, poses in zip(sources, old) for frame, expected in zip(frames, poses)) < .001
    assert int(rt.sliderTime.frame) == chosen_slider
    report["linear_bake"] = {"baked_nodes": len(copies), "source_vehicle_parts": len(parts),
                             "sampled_frames": frames, "maximum_matrix_component_error": peak_error}

    yield
    undo = report["undo"]
    undo["before_undo"] = undo_state()
    undo["new_bake_entries"] = (undo["after_bake"]["undo_names"].count("CityTraffic bake animation")
                                - undo["before_bake"]["undo_names"].count("CityTraffic bake animation"))
    stage("undo the group and all its copies")
    if undo["before_undo"]["holding"]:
        undo["command_error"] = "The script already owns the active hold. Undo was left to the idle-host proof."
    elif undo["new_bake_entries"] != 1:
        undo["command_error"] = "Bake did not register a separate undo entry."
    else:
        try:
            pymxs.run_undo()
        except RuntimeError as error:
            undo["command_error"] = str(error)
    undo["after_undo"] = undo_state()
    scene_after = scene_index()
    selected_after = selection_handles()
    undo["lost_nodes"] = {value: scene_before[value] for value in scene_before.keys() - scene_after.keys()}
    undo["remaining_new_nodes"] = {value: scene_after[value] for value in scene_after.keys() - scene_before.keys()}
    undo["lost_selection_handles"] = sorted(selected_before - selected_after)
    undo["added_selection_handles"] = sorted(selected_after - selected_before)
    undo_ok = ("command_error" not in undo and scene_after.keys() == scene_before.keys()
               and selected_after == selected_before)
    undo["passed"] = undo_ok
    if not undo_ok:
        stage("reopen the calibration after the undo mismatch")
        assert rt.loadMaxFile(str(calibration), quiet=True, useFileUnits=True)
    body, rig = node_for(originals[0]), node_for(rig_id)

    stage("bake the active range using editable smooth tracks")
    rt.select(rt.Array(body, rig))
    assert lib.ctBake(1, 300, 400, 12, 0, " ") == 1, lib.ctStatus()
    smooth_group = copy_group()
    assert smooth_group.name.startswith("Anim")
    smooth = list(smooth_group.children)[0]
    smooth_tracks = transform_tracks(smooth)
    expected_active = [-14, -2, 10, 22, 34]
    actual_classes = [class_id(track) for track in smooth_tracks]
    assert actual_classes == SMOOTH_TRACKS, actual_classes
    actual_times = [key_times(track) for track in smooth_tracks]
    assert actual_times == [expected_active] * 3, actual_times
    smooth_poses = [matrix(smooth, frame) for frame in expected_active]
    smooth_delta = max(diff(pose, matrix(body, frame)) for frame, pose in zip(expected_active, smooth_poses))
    assert smooth_delta < .025, smooth_delta
    report["active_bake"] = {"sampled_frames": expected_active, "maximum_matrix_component_error": smooth_delta}
    smooth_id, smooth_group_id = handle(smooth), handle(smooth_group)
    stage("save and reopen the baked animation")
    result_scene = out / "Bake active range.max"
    assert rt.saveMaxFile(str(result_scene), quiet=True)
    assert rt.loadMaxFile(str(result_scene), quiet=True, useFileUnits=True)
    smooth = node_for(smooth_id)
    assert handle(smooth.parent) == smooth_group_id and rt.isGroupHead(node_for(smooth_group_id))
    assert class_id(smooth.controller) == PRS
    reopened_tracks = transform_tracks(smooth)
    assert [class_id(track) for track in reopened_tracks] == SMOOTH_TRACKS
    assert [key_times(track) for track in reopened_tracks] == [expected_active] * 3
    reopen_delta = max(diff(matrix(smooth, frame), pose) for frame, pose in zip(expected_active, smooth_poses))
    assert reopen_delta < .001, reopen_delta
    assert all(class_id(node_for(value).controller) == source_class for value in originals[:7])
    report["active_bake"]["reopened_maximum_matrix_component_error"] = reopen_delta
    report["undo_restored_original_selection"] = undo_ok
    report["success"] = undo_ok
    stage("complete")
    assert undo_ok, undo


def record_error():
    report["error"] = traceback.format_exc()
    stage(report.get("stage", "start proof"))


def run_idle():
    from PySide6.QtCore import QCoreApplication, QThread, QTimer

    proof = bake_proof()
    app = QCoreApplication.instance()
    deadline = time.monotonic() + 40
    report["host_mode"] = "full Max UI event loop"

    def finish(code):
        (out / "window-python-finished").write_text(str(code), encoding="utf-8")
        # Return from the Qt callback before Max tears down the Python and Qt runtimes.
        rt.setSaveRequired(False)
        rt.windows.postMessage(rt.windows.getMAXHWND(),0x0010,0,0)

    def tick():
        nonlocal deadline
        try:
            assert QThread.currentThread() == app.thread(), "Proof must run on the Max UI thread."
            if rt.theHold.Holding():
                assert time.monotonic() < deadline, "Max remained inside another Undo transaction."
                QTimer.singleShot(100, tick)
                return
            next(proof)
        except StopIteration:
            finish(0)
        except BaseException:
            record_error()
            finish(1)
        else:
            deadline = time.monotonic() + 40
            QTimer.singleShot(100, tick)

    stage("waiting for the full Max UI event loop")
    QTimer.singleShot(200, tick)


if os.environ.get("CT_BAKE_IDLE") == "1":
    try:
        run_idle()
    except BaseException:
        record_error()
        (out / "window-python-finished").write_text("1", encoding="utf-8")
        rt.execute("quitMAX #noPrompt exitCode:1")
else:
    report["host_mode"] = "synchronous script"
    try:
        for _ in bake_proof():
            pass
    except BaseException:
        record_error()
        raise
