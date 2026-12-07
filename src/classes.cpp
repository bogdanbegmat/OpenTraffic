#include "classes.h"
#include "class_resources.h"
#include "viewport_guides.h"
#include "fleet_controls.hpp"
#include "part_cache.h"
#include "vehicle_dynamics.h"
#include "vendor_motion.h"

#include <commctrl.h>
#include <custattrib.h>
#include <decomp.h>
#include <icustattribcontainer.h>
#include <iparamm2.h>
#include <units.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <numbers>
#include <optional>
#include <span>

namespace ct {
namespace {

constexpr BlockID kParams = 0;
constexpr int kParamRef = 0;
constexpr USHORT kVendorMotion = 0x000a;
constexpr USHORT kPartMotion = 0x5440;
constexpr USHORT kRigCurves = 0x5441;
constexpr USHORT kFallbackMotion = 0x5442;
constexpr USHORT kFallbackBinding = 0x5443;
constexpr uint32_t kRigCurvesVersion = 1;
constexpr uint32_t kFallbackVersion = 1;
constexpr uint32_t kNodeFallbackVersion = 2;
constexpr ParamID kTraceRig = part::Offset + 1;
const Class_ID kFallbackClass(0x700346b7, 0x17ea23ce);
HINSTANCE moduleHandle = nullptr;

class Descriptor final : public ClassDesc2 {
public:
    Descriptor(Kind kind, SClass_ID superClass, Class_ID classId,
               const MCHAR* displayName, const MCHAR* scriptName)
        : kind_(kind), superClass_(superClass), classId_(classId),
          displayName_(displayName), scriptName_(scriptName) {}

    int IsPublic() override { return kind_ != Kind::Vehicle; }
    void* Create(BOOL loading) override;
    const MCHAR* ClassName() override { return displayName_; }
    const MCHAR* NonLocalizedClassName() override {
        return kind_ == Kind::Part ? scriptName_ : displayName_;
    }
    const MCHAR* InternalName() override { return scriptName_; }
    SClass_ID SuperClassID() override { return superClass_; }
    Class_ID ClassID() override { return classId_; }
    const MCHAR* Category() override { return _M("OpenTraffic"); }
    HINSTANCE HInstance() override { return moduleHandle; }

    Kind kind() const { return kind_; }

private:
    Kind kind_;
    SClass_ID superClass_;
    Class_ID classId_;
    const MCHAR* displayName_;
    const MCHAR* scriptName_;
};

Descriptor roadDesc(Kind::Road, WSM_CLASS_ID, Class_ID(1979214923, 8013032),
                    _M("OpenTraffic Road"), _M("CityTraffic_Road"));
Descriptor crossDesc(Kind::Cross, WSM_CLASS_ID, Class_ID(769227051, 1148068077),
                     _M("OpenTraffic Cross"), _M("CityTraffic_Cross"));
Descriptor vehicleDesc(Kind::Vehicle, HELPER_CLASS_ID, Class_ID(2096529105, 460071298),
                       _M("Vehicle"), _M("Vehicle"));
Descriptor busDesc(Kind::BusStop, HELPER_CLASS_ID, Class_ID(1411731833, 259466107),
                   _M("BusStop"), _M("BusStop"));
Descriptor parkingDesc(Kind::Parking, HELPER_CLASS_ID, Class_ID(1017671473, 1955294601),
                       _M("Parking"), _M("Parking"));
Descriptor stopDesc(Kind::StopLine, HELPER_CLASS_ID, Class_ID(1049364622, 1234505801),
                    _M("StopLine"), _M("StopLine"));
Descriptor obstacleDesc(Kind::Obstacle, HELPER_CLASS_ID, Class_ID(1527465654, 1857974847),
                        _M("Obstacle"), _M("Obstacle"));
Descriptor limiterDesc(Kind::SpeedLimiter, HELPER_CLASS_ID, Class_ID(359270786, 94204118),
                       _M("SpeedLimiter"), _M("SpeedLimiter"));
Descriptor signalDesc(Kind::TrafficLight, HELPER_CLASS_ID, Class_ID(2039157154, 2130067939),
                      _M("TrafficLight"), _M("TrafficLight"));
Descriptor partDesc(Kind::Part, CTRL_MATRIX3_CLASS_ID, Class_ID(602230802, 2066830991),
                    _M("OpenTraffic Motion"), _M("CityTraffic2Matrix3Controller"));

const std::array descriptors{
    &roadDesc, &crossDesc, &vehicleDesc, &busDesc, &parkingDesc, &stopDesc,
    &obstacleDesc, &limiterDesc, &signalDesc, &partDesc
};

Descriptor* DescriptorFor(Kind kind) {
    const int index = static_cast<int>(kind) - 1;
    return index >= 0 && index < static_cast<int>(descriptors.size()) ? descriptors[index] : nullptr;
}

constexpr int kSignalSlots = 24;
static_assert(CTF_STEP_24 - CTF_STEP_01 + 1 == kSignalSlots);

int SignalSlot(TimeValue t, int period) {
    const int64_t duration = std::max(1, period);
    const int64_t elapsed = (static_cast<int64_t>(t) % duration + duration) % duration;
    return static_cast<int>(elapsed * kSignalSlots / duration);
}

class CheckGrid : public ParamMap2UserDlgProc {
public:
    CheckGrid(ParamID param, int firstControl, int count, const MCHAR* undoName)
        : param_(param), firstControl_(firstControl), count_(count), undoName_(undoName) {}

    void DeleteThis() override {}

    void Update(TimeValue t, Interval& valid, IParamMap2* map) override {
        IParamBlock2* block = map->GetParamBlock();
        if (!block) return;
        HWND dialog = map->GetHWnd();
        const int count = std::min(count_, block->Count(param_));
        const bool editable = CanEdit(*block, t, valid);
        for (int i = 0; i < count_; ++i) {
            const int control = firstControl_ + i;
            HWND button = GetDlgItem(dialog, control);
            if (!button) continue;
            const bool enabled = editable && i < count;
            if (bool(IsWindowEnabled(button)) != enabled) EnableWindow(button, enabled);
            const UINT state = i < count && block->GetInt(param_, t, valid, i) ? BST_CHECKED : BST_UNCHECKED;
            if (IsDlgButtonChecked(dialog, control) != state) CheckDlgButton(dialog, control, state);
        }
    }

    INT_PTR DlgProc(TimeValue t, IParamMap2* map, HWND dialog, UINT message,
                    WPARAM wParam, LPARAM) override {
        if (message == WM_INITDIALOG) {
            Interval valid = FOREVER;
            Update(t, valid, map);
        }
        if (message != WM_COMMAND || HIWORD(wParam) != BN_CLICKED) return FALSE;
        const int control = LOWORD(wParam);
        const int index = control - firstControl_;
        IParamBlock2* block = map->GetParamBlock();
        if (index < 0 || index >= count_ || !block || index >= block->Count(param_)) return FALSE;
        Interval valid = FOREVER;
        if (!CanEdit(*block, t, valid)) return TRUE;
        const bool ownHold = !theHold.Holding();
        if (ownHold) theHold.Begin();
        const BOOL okay = block->SetValue(param_, t, IsDlgButtonChecked(dialog, control) == BST_CHECKED, index);
        if (ownHold) {
            if (okay) theHold.Accept(undoName_);
            else theHold.Cancel();
        }
        if (okay) GetCOREInterface()->RedrawViews(t);
        return TRUE;
    }

protected:
    virtual bool CanEdit(IParamBlock2&, TimeValue, Interval&) const { return true; }

private:
    ParamID param_;
    int firstControl_;
    int count_;
    const MCHAR* undoName_;
};

class SignalCycle final : public CheckGrid {
public:
    SignalCycle() : CheckGrid(helper::SignalDiagram, CTF_STEP_01, kSignalSlots, _M("Traffic signal cycle")) {}

    void Update(TimeValue t, Interval& valid, IParamMap2* map) override {
        IParamBlock2* block = map->GetParamBlock();
        if (!block) return;
        const bool timed = CanEdit(*block, t, valid);
        const int active = timed ? SignalSlot(t, block->GetInt(helper::SignalPeriod, t, valid)) : -1;
        map->Enable(helper::SignalPeriod, timed);
        map->Enable(helper::SignalInput, !timed);
        HWND dialog = map->GetHWnd();
        for (int i = 0; i < kSignalSlots; ++i) {
            HWND button = GetDlgItem(dialog, CTF_STEP_01 + i);
            if (!button) continue;
            DWORD_PTR previous = 0;
            const DWORD_PTR current = i == active;
            if ((!GetWindowSubclass(button, SlotProc, 1, &previous) || previous != current) &&
                SetWindowSubclass(button, SlotProc, 1, current)) {
                InvalidateRect(button, nullptr, FALSE);
            }
        }
        CheckGrid::Update(t, valid, map);
        if (timed) valid &= Interval(t, t);
    }

    INT_PTR DlgProc(TimeValue t, IParamMap2* map, HWND dialog, UINT message,
                    WPARAM wParam, LPARAM lParam) override {
        const auto handled = CheckGrid::DlgProc(t, map, dialog, message, wParam, lParam);
        if (handled && message == WM_COMMAND) {
            Interval valid = FOREVER;
            Update(t, valid, map);
        }
        return handled;
    }

protected:
    bool CanEdit(IParamBlock2& block, TimeValue t, Interval& valid) const override {
        return block.GetInt(helper::SignalMode, t, valid) == 0;
    }

private:
    static void DrawSlot(HWND button, HDC dc, bool active) {
        RECT rect{};
        GetClientRect(button, &rect);
        if (rect.right < 4 || rect.bottom < 8) return;
        const LRESULT state = SendMessage(button, BM_GETSTATE, 0, 0);
        const bool green = (state & BST_CHECKED) != 0;
        const bool enabled = IsWindowEnabled(button) != FALSE;
        HIGHCONTRASTW contrast{sizeof(HIGHCONTRASTW)};
        SystemParametersInfoW(SPI_GETHIGHCONTRAST, contrast.cbSize, &contrast, 0);
        const bool highContrast = (contrast.dwFlags & HCF_HIGHCONTRASTON) != 0;
        const auto brush = static_cast<HBRUSH>(GetStockObject(DC_BRUSH));
        const COLORREF seam = highContrast ? GetSysColor(COLOR_WINDOWTEXT) : RGB(43, 43, 43);
        const COLORREF oldColor = SetDCBrushColor(dc, seam);
        FillRect(dc, &rect, brush);

        RECT cell{0, 3, rect.right - 1, rect.bottom};
        COLORREF fill = green ? RGB(38, 129, 80) : RGB(156, 61, 69);
        if (!enabled) fill = green ? RGB(67, 87, 73) : RGB(91, 73, 75);
        if (highContrast) fill = GetSysColor(COLOR_WINDOW);
        if (enabled && (state & BST_PUSHED)) fill = GetSysColor(COLOR_HIGHLIGHT);
        SetDCBrushColor(dc, fill);
        FillRect(dc, &cell, brush);

        // Colour and shape distinguish the two states, including in high contrast.
        const LONG x = (cell.left + cell.right) / 2;
        const LONG y = (cell.top + cell.bottom) / 2;
        RECT mark{x - 1, y - (green ? 1 : 0), x + 2, y + (green ? 2 : 1)};
        const COLORREF ink = highContrast ? GetSysColor(enabled ? COLOR_WINDOWTEXT : COLOR_GRAYTEXT)
                                         : (enabled ? RGB(255, 255, 255) : RGB(172, 172, 172));
        SetDCBrushColor(dc, enabled && (state & BST_PUSHED) ? GetSysColor(COLOR_HIGHLIGHTTEXT) : ink);
        FillRect(dc, &mark, brush);
        if (active && enabled) {
            RECT playhead{cell.left, 0, cell.right, 2};
            SetDCBrushColor(dc, highContrast ? GetSysColor(COLOR_HIGHLIGHT) : RGB(255, 218, 112));
            FillRect(dc, &playhead, brush);
        }
        if (GetFocus() == button && !(SendMessage(button, WM_QUERYUISTATE, 0, 0) & UISF_HIDEFOCUS)) {
            DrawFocusRect(dc, &cell);
        }
        SetDCBrushColor(dc, oldColor);
    }

    static LRESULT CALLBACK SlotProc(HWND button, UINT message, WPARAM wParam, LPARAM lParam,
                                    UINT_PTR id, DWORD_PTR active) {
        // Keep the native checkbox state, accessibility provider and Space behaviour.
        switch (message) {
        case WM_PAINT: {
            PAINTSTRUCT paint{};
            HDC dc = wParam ? reinterpret_cast<HDC>(wParam) : BeginPaint(button, &paint);
            if (dc) DrawSlot(button, dc, active != 0);
            if (!wParam) EndPaint(button, &paint);
            return 0;
        }
        case WM_PRINTCLIENT:
            if (wParam) DrawSlot(button, reinterpret_cast<HDC>(wParam), active != 0);
            return 0;
        case WM_ERASEBKGND:
            return TRUE;
        case WM_GETDLGCODE: {
            const LRESULT code = DefSubclassProc(button, message, wParam, lParam);
            return wParam == VK_LEFT || wParam == VK_RIGHT ? code | DLGC_WANTARROWS : code;
        }
        case WM_KEYDOWN:
            if (wParam == VK_LEFT || wParam == VK_RIGHT) {
                const int current = GetDlgCtrlID(button) - CTF_STEP_01;
                const int next = (current + (wParam == VK_LEFT ? -1 : 1) + kSignalSlots) % kSignalSlots;
                if (HWND target = GetDlgItem(GetParent(button), CTF_STEP_01 + next); IsWindowEnabled(target))
                    SetFocus(target);
                return 0;
            }
            break;
        case WM_SETFOCUS:
            // Tab enters the strip once and arrows move the tab stop through individual steps.
            for (int i = 0; i < kSignalSlots; ++i) {
                HWND slot = GetDlgItem(GetParent(button), CTF_STEP_01 + i);
                if (!slot) continue;
                const auto style = GetWindowLongPtr(slot, GWL_STYLE);
                const auto desired = slot == button ? style | WS_TABSTOP : style & ~WS_TABSTOP;
                if (style != desired) SetWindowLongPtr(slot, GWL_STYLE, desired);
            }
            [[fallthrough]];
        case WM_KILLFOCUS:
        case WM_ENABLE:
        case BM_SETCHECK:
        case BM_SETSTATE:
        case WM_UPDATEUISTATE:
        case WM_SYSCOLORCHANGE:
        case WM_SETTINGCHANGE: {
            const LRESULT result = DefSubclassProc(button, message, wParam, lParam);
            InvalidateRect(button, nullptr, FALSE);
            return result;
        }
        case WM_NCDESTROY:
            RemoveWindowSubclass(button, SlotProc, id);
            break;
        }
        return DefSubclassProc(button, message, wParam, lParam);
    }
};

CheckGrid roadClasses(road::EnabledClasses, CTF_CARS, 3, _M("Traffic vehicle classes"));
SignalCycle signalSteps;

#define CT_BLOCK(desc, name, dialog, title, proc) \
    kParams, _M(name), 0, &desc, P_AUTO_CONSTRUCT | P_AUTO_UI, kParamRef, dialog, title, 0, 0, proc
#define CT_SPIN(type, control) p_ui, TYPE_SPINNER, type, control, control + 1, SPIN_AUTOSCALE
#define CT_WORLD(id, name, flags, title, def, min, max, control) \
    id, _M(name), TYPE_WORLD, flags, title, p_default, def, p_range, min, max, \
    p_defaults_and_ranges_in_meters, CT_SPIN(EDITTYPE_UNIVERSE, control), p_end
#define CT_FLOAT(id, name, flags, title, def, min, max, control) \
    id, _M(name), TYPE_FLOAT, flags, title, p_default, def, p_range, min, max, \
    CT_SPIN(EDITTYPE_FLOAT, control), p_end
#define CT_INT(id, name, flags, title, def, min, max, control) \
    id, _M(name), TYPE_INT, flags, title, p_default, def, p_range, min, max, \
    CT_SPIN(EDITTYPE_INT, control), p_end
#define CT_BOOL(id, name, title, def, control) \
    id, _M(name), TYPE_BOOL, 0, title, p_default, def, p_ui, TYPE_SINGLECHECKBOX, control, p_end
#define CT_DIMENSIONS(width, length) \
    CT_WORLD(helper::Width, "Width", 0, CTS_WIDTH, width, 0.001, 10000000.0, CTF_WIDTH), \
    CT_WORLD(helper::Length, "Length", 0, CTS_LENGTH, length, 0.001, 10000000.0, CTF_LENGTH)

ParamBlockDesc2 roadParams(
    CT_BLOCK(roadDesc, "CityTrafficRoadParams", CTD_ROAD, CTS_ROAD, &roadClasses),
    CT_WORLD(road::Shift, "Road_Shift", P_ANIMATABLE, CTS_SHIFT, 0.0, -10000.0, 10000.0, CTF_SHIFT),
    CT_WORLD(road::LaneWidth, "Strip_Width", P_ANIMATABLE, CTS_LANE_WIDTH, 4.2, 0.001, 10000000.0, CTF_LANE_WIDTH),
    CT_INT(road::Forward, "Forward_Strip", P_ANIMATABLE, CTS_FORWARD, 1, 0, 32, CTF_FORWARD),
    CT_INT(road::Backward, "Backward_Strip", P_ANIMATABLE, CTS_BACKWARD, 1, 0, 32, CTF_BACKWARD),
    CT_BOOL(road::Reverse, "reverse", CTS_REVERSE, FALSE, CTF_REVERSE),
    CT_FLOAT(road::Speed, "Max_Speed", P_ANIMATABLE, CTS_SPEED, 100.0, 0.0, 1000000.0, CTF_SPEED),
    road::EnabledClasses, _M("Enable"), TYPE_BOOL_TAB, 3, 0, CTS_ENABLE, p_end,
    p_end);

ParamBlockDesc2 crossParams(
    CT_BLOCK(crossDesc, "CityTrafficCrossParams", CTD_CROSS, CTS_CROSS, nullptr),
    CT_BOOL(cross::Left, "Left_Turn", CTS_LEFT, TRUE, CTF_LEFT),
    CT_BOOL(cross::Right, "Right_Turn", CTS_RIGHT, TRUE, CTF_RIGHT),
    CT_FLOAT(cross::Speed, "Max_Speed", P_ANIMATABLE, CTS_SPEED, 100.0, 0.0, 1000000.0, CTF_SPEED),
    p_end);

ParamBlockDesc2 vehicleParams(
    CT_BLOCK(vehicleDesc, "VehicleParams", CTD_VEHICLE, CTS_VEHICLE, nullptr),
    CT_WORLD(vehicle::Length, "Lenght", 0, CTS_LENGTH, 4.5, 0.001, 10000000.0, CTF_LENGTH),
    CT_WORLD(vehicle::Width, "width", 0, CTS_WIDTH, 1.8, 0.001, 10000000.0, CTF_WIDTH),
    CT_WORLD(vehicle::Height, "height", 0, CTS_HEIGHT, 1.5, 0.001, 10000000.0, CTF_HEIGHT),
    CT_FLOAT(vehicle::Acceleration, "Acceleration", 0, CTS_ACCEL, 3.0, 0.001, 1000.0, CTF_ACCEL),
    CT_FLOAT(vehicle::Maneuverability, "Maneuverable", 0, CTS_MANEUVER, 15.0, 0.0, 1000.0, CTF_MANEUVER),
    CT_FLOAT(vehicle::Speed, "Max_Speed", 0, CTS_SPEED, 200.0, 0.0, 1000000.0, CTF_SPEED),
    CT_FLOAT(vehicle::Rigidity, "Rigidity", 0, CTS_RIGIDITY, 200.0, 0.0, 1000000.0, CTF_RIGIDITY),
    vehicle::Type, _M("type"), TYPE_INT, 0, CTS_TYPE, p_default, 0, p_range, 0, 2,
        p_ui, TYPE_RADIO, 3, CTF_TYPE_CAR, CTF_TYPE_BUS, CTF_TYPE_TRUCK, p_end,
    vehicle::AxleCount, _M("Wheel_Count"), TYPE_INT, 0, CTS_AXLES,
        p_default, 2, p_range, 2, 3, p_end,
    vehicle::WheelSize, _M("Wheel_Size"), TYPE_POINT3_TAB, 3, 0, CTS_WHEEL_SIZE, p_end,
    vehicle::WheelPosition, _M("Wheel_Pos"), TYPE_POINT3_TAB, 3, 0, CTS_WHEEL_POS, p_end,
    CT_FLOAT(vehicle::StopTime, "Stop_Time", 0, CTS_DWELL, 60.0, 0.0, 1000000.0, CTF_DWELL),
    p_end);

ParamBlockDesc2 busParams(
    CT_BLOCK(busDesc, "BusStopParams", CTD_BUS_STOP, CTS_BUS_STOP, nullptr),
    CT_DIMENSIONS(1.0, 1.0),
    CT_BOOL(helper::Reverse, "reverse", CTS_REVERSE, FALSE, CTF_REVERSE),
    p_end);

ParamBlockDesc2 parkingParams(
    CT_BLOCK(parkingDesc, "ParkingParams", CTD_PARKING, CTS_PARKING, nullptr),
    CT_DIMENSIONS(1.0, 1.0),
    helper::AccessAngle, _M("Access_Angle"), TYPE_FLOAT, 0, CTS_ANGLE,
        p_default, 0.0, p_range, -90.0, 90.0, CT_SPIN(EDITTYPE_FLOAT, CTF_ANGLE), p_end,
    p_end);

ParamBlockDesc2 stopParams(
    CT_BLOCK(stopDesc, "StopLineParams", CTD_STOP_LINE, CTS_STOP_LINE, nullptr),
    CT_DIMENSIONS(1.0, 1.0),
    p_end);

ParamBlockDesc2 obstacleParams(
    CT_BLOCK(obstacleDesc, "ObstacleParams", CTD_OBSTACLE, CTS_OBSTACLE, nullptr),
    CT_DIMENSIONS(1.0, 1.0),
    p_end);

ParamBlockDesc2 limiterParams(
    CT_BLOCK(limiterDesc, "SpeedLimiterParams", CTD_SPEED_LIMIT, CTS_SPEED_LIMIT, nullptr),
    CT_DIMENSIONS(1.0, 1.0),
    CT_FLOAT(helper::Speed, "speed", P_ANIMATABLE, CTS_SPEED, 30.0, 0.0, 1000000.0, CTF_SPEED),
    p_end);

ParamBlockDesc2 signalParams(
    CT_BLOCK(signalDesc, "TrafficLightParams", CTD_SIGNAL, CTS_SIGNAL, &signalSteps),
    CT_DIMENSIONS(1.0, 1.0),
    helper::SignalMode, _M("Input_Type"), TYPE_INT, 0, CTS_SIGNAL_MODE, p_default, 0, p_range, 0, 1,
        p_ui, TYPE_RADIO, 2, CTF_TIMED, CTF_ANIMATED, p_end,
    helper::SignalPeriod, _M("Period"), TYPE_INT, 0, CTS_PERIOD,
        p_default, 48000, p_range, 1, 86400000, CT_SPIN(EDITTYPE_TIME, CTF_PERIOD), p_end,
    helper::SignalDiagram, _M("Diagram"), TYPE_INT_TAB, kSignalSlots, 0, CTS_DIAGRAM, p_end,
    CT_FLOAT(helper::SignalInput, "User_Input", P_ANIMATABLE, CTS_INPUT, 100.0, 0.0, 100.0, CTF_INPUT),
    p_end);

ParamBlockDesc2 partParams(
    kParams, _M("CityTrafficControllerParams"), 0, &partDesc, P_AUTO_CONSTRUCT, kParamRef,
    part::Rig, _M("Vehicle_Node"), TYPE_INODE, 0, CTS_RIG, p_end,
    part::Index, _M("Object_Num"), TYPE_INT, 0, CTS_PART, p_default, 0, p_end,
    part::Offset, _M("Object_Position"), TYPE_MATRIX3, 0, CTS_OFFSET, p_end,
    kTraceRig, _M("traceOwner"), TYPE_INODE,
        P_INVISIBLE | P_READ_ONLY | P_READ_SECOND_FLAG_VALUE, P_NO_MACRO_RECORDER, 0, p_end,
    p_end);

#undef CT_BLOCK
#undef CT_DIMENSIONS
#undef CT_BOOL
#undef CT_INT
#undef CT_FLOAT
#undef CT_WORLD
#undef CT_SPIN

template<typename MaxBase>
class Parameters : public MaxBase {
public:
    explicit Parameters(Descriptor& descriptor) : descriptor_(descriptor) {
        descriptor_.MakeAutoParamBlocks(this);
    }

    Class_ID ClassID() override { return descriptor_.ClassID(); }
    void GetClassName(MSTR& name, bool localized) const override {
        name = localized ? descriptor_.ClassName() : descriptor_.NonLocalizedClassName();
    }
    void DeleteThis() override { delete this; }
    int NumRefs() override { return 1; }
    RefTargetHandle GetReference(int i) override { return i == kParamRef ? block_ : nullptr; }
    int NumSubs() override { return 1; }
    Animatable* SubAnim(int i) override { return GetReference(i); }
    MSTR SubAnimName(int, bool) override { return _M("Parameters"); }
    int NumParamBlocks() override { return 1; }
    IParamBlock2* GetParamBlock(int i) override { return i == kParamRef ? block_ : nullptr; }
    IParamBlock2* GetParamBlockByID(BlockID id) override { return id == kParams ? block_ : nullptr; }
    RefResult NotifyRefChanged(const Interval&, RefTargetHandle origin, PartID&, RefMessage message, BOOL) override {
        if (message == REFMSG_CHANGE && origin == block_) {
            auto* desc = descriptor_.GetParamBlockDescByID(kParams);
            if (desc) desc->InvalidateUI();
        }
        return REF_SUCCEED;
    }

protected:
    void SetReference(int i, RefTargetHandle reference) override {
        if (i == kParamRef) block_ = static_cast<IParamBlock2*>(reference);
    }
    void CloneParams(Parameters* copy, RemapDir& remap) {
        copy->ReplaceReference(kParamRef, remap.CloneRef(block_));
        MaxBase::BaseClone(this, copy, remap);
    }
    const MCHAR* Name() const { return descriptor_.ClassName(); }
    Kind Type() const { return descriptor_.kind(); }
    Descriptor& descriptor_;
    IParamBlock2* block_ = nullptr;
};

using part_cache::Rows;

Rows ToRows(const Matrix3& matrix) {
    Rows result{};
    for (int row = 0; row < 4; ++row) {
        const Point3 p = matrix.GetRow(row);
        result[row * 3] = p.x;
        result[row * 3 + 1] = p.y;
        result[row * 3 + 2] = p.z;
    }
    return result;
}

Matrix3 FromRows(const Rows& rows) {
    Matrix3 matrix;
    for (int i = 0; i < 4; ++i) {
        matrix.SetRow(i, Point3(rows[i * 3], rows[i * 3 + 1], rows[i * 3 + 2]));
    }
    return matrix;
}

bool ReadBytes(ILoad* load, void* data, ULONG size) {
    ULONG actual = 0;
    return load->Read(static_cast<BYTE*>(data), size, &actual) == IO_OK && actual == size;
}

bool WriteBytes(ISave* save, const void* data, ULONG size) {
    ULONG actual = 0;
    return save->Write(static_cast<const BYTE*>(data), size, &actual) == IO_OK && actual == size;
}

template<typename Pod>
bool ReadValue(ILoad* load, Pod& data) {
    return ReadBytes(load, &data, sizeof(Pod));
}

template<typename Pod>
bool WriteValue(ISave* save, const Pod& data) {
    return WriteBytes(save, &data, sizeof(Pod));
}

float UnitsPerMetre() {
    const double scale = GetSystemUnitScale(UNITS_METERS);
    return static_cast<float>(std::isfinite(scale) && scale > 0 ? 1.0 / scale : 1.0);
}

class RoadModifier final : public Parameters<WSModifier> {
public:
    RoadModifier(Descriptor& descriptor, BOOL loading) : Parameters(descriptor) {
        if (!loading && Type() == Kind::Road) {
            for (int i = 0; i < 3; ++i) block_->SetValue(road::EnabledClasses, 0, TRUE, i);
        }
        RegisterGuideLayer(this);
    }
    ~RoadModifier() override { UnregisterGuideLayer(this); }

    const MCHAR* GetObjectName(bool) const override { return Name(); }
    Class_ID InputType() override { return Class_ID(GENERIC_SHAPE_CLASS_ID, 0); }
    ChannelMask ChannelsUsed() override { return GEOM_CHANNEL | TOPO_CHANNEL; }
    ChannelMask ChannelsChanged() override { return ALL_CHANNELS; }
    void ModifyObject(TimeValue t, ModContext& context, ObjectState* os, INode*) override {
        BuildGuideShape(this,context,t,os);
    }
    void NotifyInputChanged(const Interval&,PartID part,RefMessage message,ModContext*) override {
        if (message!=REFMSG_CHANGE) return;
        if (Type()==Kind::Road) InvalidateCrossings();
        else if (part & (PART_GEOM|PART_TOPO|PART_TM)) JunctionEdited();
    }
    void EnableMod() override { WSModifier::EnableMod(); if (Type()==Kind::Road) InvalidateCrossings(); }
    void DisableMod() override { WSModifier::DisableMod(); if (Type()==Kind::Road) InvalidateCrossings(); }
    void EnableModInViews() override { WSModifier::EnableModInViews(); if (Type()==Kind::Road) InvalidateCrossings(); }
    void DisableModInViews() override { WSModifier::DisableModInViews(); if (Type()==Kind::Road) InvalidateCrossings(); }
    RefResult NotifyRefChanged(const Interval& valid,RefTargetHandle origin,PartID& part,
                               RefMessage message,BOOL propagate) override {
        if (origin==block_ && message==REFMSG_CHANGE) {
            if (Type()==Kind::Road) InvalidateCrossings();
            else JunctionEdited();
        }
        return Parameters::NotifyRefChanged(valid,origin,part,message,propagate);
    }
    CreateMouseCallBack* GetCreateMouseCallBack() override { return nullptr; }
    Interval LocalValidity(TimeValue) override { return FOREVER; }
    void BeginEditParams(IObjParam* ip, ULONG flags, Animatable* prev) override {
        descriptor_.BeginEditParams(ip, this, flags, prev);
        if (Type()==Kind::Cross) JunctionPanelOpened(this);
    }
    void EndEditParams(IObjParam* ip, ULONG flags, Animatable* next) override {
        descriptor_.EndEditParams(ip, this, flags, next);
    }
    RefTargetHandle Clone(RemapDir& remap) override {
        auto* copy = new RoadModifier(descriptor_, TRUE);
        CloneParams(copy, remap);
        return copy;
    }
};

class PlaceHelper final : public CreateMouseCallBack {
public:
    void bind(Kind kind,IParamBlock2* params) { kind_=kind; params_=params; }
    int proc(ViewExp* view, int message, int point, int, IPoint2 mouse, Matrix3& transform) override {
        if (!view || !view->IsAlive() || message == MOUSE_ABORT) return CREATE_ABORT;
        if (message == MOUSE_FREEMOVE) view->SnapPreview(mouse, mouse, nullptr, SNAP_IN_PLANE);
        if (message != MOUSE_POINT && message != MOUSE_MOVE) return CREATE_CONTINUE;
        const Point3 p=view->SnapPoint(mouse,mouse,nullptr,SNAP_IN_PLANE);
        if (point==0) {
            origin_=p;
            transform=TransMatrix(origin_);
        } else if (point==1 && params_) {
            const auto delta=p-origin_;
            const float width=std::abs(delta.x)*(kind_==Kind::Parking?2.f:1.f);
            const float length=std::abs(delta.y)*(kind_==Kind::Parking || kind_==Kind::BusStop?2.f:1.f);
            if (width>0 && length>0) {
                params_->SetValue(helper::Width,0,width);
                params_->SetValue(helper::Length,0,length);
            }
            if (message==MOUSE_POINT) return width>0 && length>0?CREATE_STOP:CREATE_ABORT;
        }
        return CREATE_CONTINUE;
    }
private:
    Point3 origin_{0,0,0};
    Kind kind_=Kind::None;
    IParamBlock2* params_=nullptr;
};

struct RigMotionState {
    std::shared_ptr<const std::vector<std::byte>> legacyBytes;
    std::shared_ptr<const LegacyMotion> legacyMotion;
    PreparedRigCurves curves;

    bool operator==(const RigMotionState&) const = default;
};

class TrafficHelper final : public Parameters<HelperObject> {
public:
    TrafficHelper(Descriptor& descriptor, BOOL loading) : Parameters(descriptor) {
        if (loading || Type() != Kind::TrafficLight) return;
        for (int i = 0; i < kSignalSlots; ++i) block_->SetValue(helper::SignalDiagram, 0, TRUE, i);
    }

    void RefAdded(RefMakerHandle maker) override {
        Parameters::RefAdded(maker);
        if (Type() == Kind::Vehicle && maker && maker->SuperClassID() == BASENODE_CLASS_ID)
            InitializeActor();
    }
    void NotifyTarget(int message, ReferenceMaker* maker) override {
        Parameters::NotifyTarget(message,maker);
        if (Type() == Kind::Vehicle && message == TARGETMSG_ATTACHING_NODE)
            InitializeActor();
    }
    const std::optional<DriveActorState>& ActorState() const { return actorState_; }
    void SetActorState(const DriveActorState& state) { actorState_ = state; }

    const MCHAR* GetObjectName(bool) const override { return Name(); }
    void InitNodeName(MSTR& name) override { name = Name(); }
    ObjectState Eval(TimeValue) override { return ObjectState(this); }
    Interval ObjectValidity(TimeValue t) override {
        Interval valid = FOREVER;
        if (block_) block_->GetValidity(t, valid);
        return valid;
    }
    int UsesWireColor() override { return TRUE; }
    CreateMouseCallBack* GetCreateMouseCallBack() override { placement_.bind(Type(),block_); return &placement_; }
    void BeginEditParams(IObjParam* ip, ULONG flags, Animatable* prev) override {
        descriptor_.BeginEditParams(ip, this, flags, prev);
    }
    void EndEditParams(IObjParam* ip, ULONG flags, Animatable* next) override {
        descriptor_.EndEditParams(ip, this, flags, next);
        ClearAFlag(A_OBJ_CREATING);
    }
    void GetLocalBoundBox(TimeValue t, INode*, ViewExp*, Box3& bounds) override;
    void GetWorldBoundBox(TimeValue t, INode* node, ViewExp* view, Box3& bounds) override {
        GetLocalBoundBox(t, node, view, bounds);
        bounds = bounds * node->GetObjectTM(t);
    }
    int Display(TimeValue t, INode* node, ViewExp* view, int) override;
    int HitTest(TimeValue t, INode* node, int type, int crossing, int, IPoint2* point, ViewExp* view) override;
    RefTargetHandle Clone(RemapDir& remap) override {
        auto* copy = new TrafficHelper(descriptor_, TRUE);
        CloneParams(copy, remap);
        copy->motion_ = motion_;
        return copy;
    }
    IOResult Load(ILoad* load) override;
    IOResult Save(ISave* save) override;
    const RigMotionState& StoredMotion() const { return motion_; }
    const PreparedRigCurves& Curves() const { return motion_.curves; }
    const LegacyMotion* CurrentMotion(bool freshOnly = false) const {
        if (motion_.curves) return &RigCurveMotion(*motion_.curves);
        return freshOnly ? nullptr : motion_.legacyMotion.get();
    }
    void SetCurves(PreparedRigCurves curves) {
        SetMotion({motion_.legacyBytes, motion_.legacyMotion, std::move(curves)});
    }
    void SetMotion(RigMotionState motion);
    void ApplyMotion(RigMotionState motion) {
        motion_ = std::move(motion);
        NotifyDependents(FOREVER, PART_ALL, REFMSG_CHANGE);
    }

private:
    void InitializeActor() {
        if (actorState_) return;
        // Real helpers reserve a construction phase in the utility's stream.
        actorState_.emplace().phase = DrawActorPhase(UtilityTraceRandom());
    }
    Point3 Size(TimeValue t) const;
    void DrawShape(TimeValue t, INode* node, GraphicsWindow& window);
    bool ReadLegacyChunk(ILoad* load);
    bool ReadRigCurvesChunk(ILoad* load);
    PlaceHelper placement_;
    RigMotionState motion_;
    std::optional<DriveActorState> actorState_;
};

class RestoreRigMotion final : public RestoreObj {
public:
    explicit RestoreRigMotion(TrafficHelper& helper) : helper_(helper), before_(helper.StoredMotion()) {}

    void Restore(int isUndo) override {
        if (isUndo) after_ = helper_.StoredMotion();
        helper_.ApplyMotion(before_);
    }
    void Redo() override { helper_.ApplyMotion(after_); }
    MSTR Description() override { return _M("OpenTraffic vehicle motion"); }

private:
    TrafficHelper& helper_;
    RigMotionState before_;
    RigMotionState after_;
};

void TrafficHelper::SetMotion(RigMotionState motion) {
    if (motion_ == motion) return;
    if (theHold.Holding()) theHold.Put(new RestoreRigMotion(*this));
    ApplyMotion(std::move(motion));
}

struct NodeMotionState {
    FallbackMotion motion;
    uint64_t generation = 0;
};

class NodeFallbackMotion final : public CustAttrib {
public:
    Class_ID ClassID() override { return kFallbackClass; }
    const MCHAR* GetName(bool) override { return _M("OpenTraffic fallback motion"); }
    void GetClassName(MSTR& name, bool localized) const override { name = _M("OpenTraffic fallback motion"); }
    void DeleteThis() override { delete this; }
    RefResult NotifyRefChanged(const Interval&, RefTargetHandle, PartID&, RefMessage, BOOL) override {
        return REF_SUCCEED;
    }
    RefTargetHandle Clone(RemapDir& remap) override {
        auto* copy = new NodeFallbackMotion;
        copy->state_ = state_;
        BaseClone(this, copy, remap);
        return copy;
    }
    IOResult Load(ILoad* load) override;
    IOResult Save(ISave* save) override;
    const NodeMotionState& State() const { return state_; }
    void SetState(INode* owner, NodeMotionState state);
    void ApplyState(INode* owner, NodeMotionState state) {
        state_ = std::move(state);
        owner->NotifyDependents(FOREVER, PART_TM, REFMSG_CHANGE);
    }

private:
    bool ReadChunk(ILoad* load);
    NodeMotionState state_;
};

class NodeFallbackDescriptor final : public ClassDesc {
public:
    int IsPublic() override { return FALSE; }
    void* Create(BOOL) override { return new NodeFallbackMotion; }
    const MCHAR* ClassName() override { return _M("OpenTraffic fallback motion"); }
    const MCHAR* NonLocalizedClassName() override { return ClassName(); }
    SClass_ID SuperClassID() override { return CUST_ATTRIB_CLASS_ID; }
    Class_ID ClassID() override { return kFallbackClass; }
    const MCHAR* Category() override { return _M(""); }
};

NodeFallbackDescriptor fallbackDesc;

NodeFallbackMotion* NodeFallback(INode* node) {
    auto* attrs = node->GetCustAttribContainer();
    if (!attrs) return nullptr;
    for (int i = 0; i < attrs->GetNumCustAttribs(); ++i) {
        auto* attr = attrs->GetCustAttrib(i);
        if (attr && attr->ClassID() == kFallbackClass)
            return static_cast<NodeFallbackMotion*>(attr);
    }
    return nullptr;
}

NodeFallbackMotion* EnsureNodeFallback(INode* node) {
    if (auto* attribute = NodeFallback(node)) return attribute;
    if (!node->GetCustAttribContainer()) node->AllocCustAttribContainer();
    auto* attrs = node->GetCustAttribContainer();
    if (!attrs) return nullptr;
    auto* attribute = new NodeFallbackMotion;
    if (attrs->AppendCustAttrib(attribute)) return attribute;
    attribute->DeleteThis();
    return nullptr;
}

class RestoreNodeFallback final : public RestoreObj {
public:
    RestoreNodeFallback(NodeFallbackMotion& attribute, INode* owner, NodeMotionState after)
        : attribute_(attribute), owner_(owner), before_(attribute.State()), after_(std::move(after)) {}

    void Restore(int) override { attribute_.ApplyState(owner_, before_); }
    void Redo() override { attribute_.ApplyState(owner_, after_); }
    MSTR Description() override { return _M("OpenTraffic fallback motion"); }

private:
    NodeFallbackMotion& attribute_;
    INode* owner_;
    NodeMotionState before_, after_;
};

void NodeFallbackMotion::SetState(INode* owner, NodeMotionState state) {
    if (theHold.Holding()) theHold.Put(new RestoreNodeFallback(*this, owner, state));
    ApplyState(owner, std::move(state));
}

bool NodeFallbackMotion::ReadChunk(ILoad* load) {
    uint32_t version = 0, flags = 0;
    NodeMotionState incoming;
    auto& motion = incoming.motion;
    if (!ReadValue(load, version) || (version != kFallbackVersion && version != kNodeFallbackVersion)
        || !ReadValue(load, incoming.generation)
        || !ReadValue(load, flags) || flags > 1
        || !ReadValue(load, motion.start) || !ReadValue(load, motion.step) || !ReadValue(load, motion.count))
        return false;
    motion.nativeOffsets = flags != 0;
    const auto readCenters = [load](Point3 (&centers)[3]) {
        for (auto& center : centers) {
            std::array<float, 3> values;
            if (!ReadValue(load, values)
                || !std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v); })) return false;
            center = Point3(values[0], values[1], values[2]);
        }
        return true;
    };
    if (!readCenters(motion.wheels)) return false;
    if (version == kNodeFallbackVersion) {
        if (!readCenters(motion.bindingWheels)) return false;
    } else {
        std::copy_n(motion.wheels, 3, motion.bindingWheels);
    }
    const uint64_t size = load->CurChunkLengthRemaining();
    if (motion.count) {
        if (!incoming.generation || !size || size > kRigCurveMaxBytes
            || !MotionRangeFits(motion.start, motion.step, motion.count)) return false;
        std::vector<std::byte> bytes(static_cast<size_t>(size));
        if (!ReadBytes(load, bytes.data(), static_cast<ULONG>(bytes.size()))) return false;
        motion.curves = DecodeRigCurves(std::move(bytes));
        if (!motion.curves) return false;
    } else if (motion.start || motion.step || size) {
        return false;
    }
    state_ = std::move(incoming);
    return true;
}

IOResult NodeFallbackMotion::Load(ILoad* load) {
    try {
        IOResult status = CustAttrib::Load(load);
        if (status != IO_OK) return status;
        bool seen = false;
        while ((status = load->OpenChunk()) == IO_OK) {
            bool okay = true;
            if (load->CurChunkID() == kFallbackMotion) {
                okay = !seen && ReadChunk(load);
                seen = true;
            }
            const IOResult closed = load->CloseChunk();
            if (!okay) return IO_ERROR;
            if (closed != IO_OK) return closed;
        }
        return status == IO_END ? IO_OK : status;
    } catch (const std::bad_alloc&) {
        return IO_ERROR;
    }
}

IOResult NodeFallbackMotion::Save(ISave* save) {
    const IOResult status = CustAttrib::Save(save);
    if (status != IO_OK) return status;
    const auto& motion = state_.motion;
    save->BeginChunk(kFallbackMotion);
    const uint32_t flags = motion.nativeOffsets ? 1u : 0u;
    bool okay = WriteValue(save, kNodeFallbackVersion) && WriteValue(save, state_.generation)
        && WriteValue(save, flags) && WriteValue(save, motion.start)
        && WriteValue(save, motion.step) && WriteValue(save, motion.count);
    const auto writeCenters = [save](const Point3 (&centers)[3]) {
        for (const auto& center : centers) {
            const std::array values{center.x, center.y, center.z};
            if (!WriteValue(save, values)) return false;
        }
        return true;
    };
    okay = okay && writeCenters(motion.wheels) && writeCenters(motion.bindingWheels);
    if (motion.curves) {
        const auto bytes = RigCurveBytes(*motion.curves);
        okay = okay && WriteBytes(save, bytes.data(), static_cast<ULONG>(bytes.size()));
    }
    save->EndChunk();
    return okay ? IO_OK : IO_ERROR;
}

void ClearFallbackMotion(INode* node) {
    auto* attribute = NodeFallback(node);
    if (!attribute || !attribute->State().motion.curves) return;
    const auto& state = attribute->State();
    FallbackMotion motion;
    motion.nativeOffsets = state.motion.nativeOffsets;
    attribute->SetState(node, {std::move(motion), state.generation});
}

Point3 TrafficHelper::Size(TimeValue t) const {
    const float minimum = .1f * UnitsPerMetre();
    if (!block_) return Point3(minimum, minimum, minimum);
    Interval valid = FOREVER;
    const bool isVehicle = Type() == Kind::Vehicle;
    const float width = block_->GetFloat(isVehicle ? vehicle::Width : helper::Width, t, valid);
    const float length = block_->GetFloat(isVehicle ? vehicle::Length : helper::Length, t, valid);
    const float height = isVehicle ? block_->GetFloat(vehicle::Height, t, valid) : 0.0f;
    return Point3(width > 0.0f ? width : minimum,
                  length > 0.0f ? length : minimum, std::max(0.0f, height));
}

constexpr float kSignalHeight = 2.3f;

void DirectionMark(GraphicsWindow& window, Point3 tip, Point3 forward, float depth, float halfWidth) {
    const Point3 base = tip - forward * depth;
    const Point3 side(forward.y, -forward.x, 0.f);
    Point3 mark[4] = {base - side * halfWidth, tip, base + side * halfWidth};
    window.polyline(3,mark,nullptr,nullptr,FALSE,nullptr);
}

void SignalLamp(GraphicsWindow& window, Point3 center, float radius, bool green) {
    const Point3 color = green ? Point3(.09f,1.f,.12f) : Point3(1.f,.06f,.04f);
    window.setColor(LINE_COLOR,color);
    constexpr int segments=24;
    Point3 rim[segments+1];
    for (int i=0;i<segments;++i) {
        const float angle=2.f*std::numbers::pi_v<float>*float(i)/segments;
        rim[i]=center+Point3(radius*std::cos(angle),0.f,radius*std::sin(angle));
    }
    window.polyline(segments,rim,nullptr,nullptr,TRUE,nullptr);
    // Chords keep the active lamp readable in both wireframe and shaded viewports.
    for (int i=-11;i<=11;++i) {
        const float z=radius*float(i)/12.f;
        const float half=std::sqrt(std::max(0.f,radius*radius-z*z));
        Point3 chord[3]={center+Point3(-half,0.f,z),center+Point3(half,0.f,z)};
        window.polyline(2,chord,nullptr,nullptr,FALSE,nullptr);
    }
}

void TrafficHelper::GetLocalBoundBox(TimeValue t, INode*, ViewExp*, Box3& bounds) {
    const Point3 size = Size(t);
    Point3 center;
    float width, length;
    ControlFootprint(Type(), size.x, size.y, center, width, length);
    const float x = width * .5f;
    const float y = length * .5f + (Type() == Kind::BusStop ? 2 * width : 0.0f);
    if (Type()==Kind::BusStop && block_ && block_->GetInt(helper::Reverse,t)) center.x=-center.x;
    const float height = Type() == Kind::TrafficLight ? size.x * kSignalHeight : size.z;
    bounds = Box3(center + Point3(-x, -y, 0.0f), center + Point3(x, y, height));
    if (Type()==Kind::Parking && block_) {
        bounds+=Point3(0.f,-y-.1f*std::min(width,length),0.f);
        VisitParkingApproach(width,length,block_->GetFloat(helper::AccessAngle,t),
            [&](Point3 r0,Point3 r1,Point3 l0,Point3 l1){bounds+=r0;bounds+=r1;bounds+=l0;bounds+=l1;});
    }
}

void TrafficHelper::DrawShape(TimeValue t, INode* node, GraphicsWindow& window) {
    Matrix3 tm = node->GetObjectTM(t);
    window.setTransform(tm);
    const Point3 size = Size(t);
    Point3 center;
    float width, length;
    ControlFootprint(Type(), size.x, size.y, center, width, length);
    const float x = width * .5f;
    const float y = length * .5f;
    // GraphicsWindow may write one extra vertex while clipping a polyline.
    Point3 footprint[5] = {center + Point3(-x, -y, 0.0f), center + Point3(x, -y, 0.0f),
                          center + Point3(x, y, 0.0f), center + Point3(-x, y, 0.0f)};
    if (Type()!=Kind::BusStop) window.polyline(4, footprint, nullptr, nullptr, TRUE, nullptr);
    const float markSize=std::min(x,y);
    const Point3 forward(0.f,1.f,0.f);
    if (Type()==Kind::Vehicle) {
        DirectionMark(window,center+Point3(0.f,.67f*y,size.z),forward,.5f*markSize,.46f*markSize);
    } else if (Type()==Kind::Obstacle) {
        Point3 first[3]={footprint[0],footprint[2]};
        Point3 second[3]={footprint[1],footprint[3]};
        window.polyline(2,first,nullptr,nullptr,FALSE,nullptr);
        window.polyline(2,second,nullptr,nullptr,FALSE,nullptr);
    } else if (Type()==Kind::Parking && block_) {
        VisitParkingApproach(width,length,block_->GetFloat(helper::AccessAngle,t),
            [&](Point3 r0,Point3 r1,Point3 l0,Point3 l1) {
                Point3 right[3]={r0,r1},left[3]={l0,l1};
                window.polyline(2,right,nullptr,nullptr,FALSE,nullptr);
                window.polyline(2,left,nullptr,nullptr,FALSE,nullptr);
            });
        DirectionMark(window,Point3(0.f,-y+.4f*markSize,0.f),forward,.6f*markSize,.6f*markSize);
        const float h=.36f*markSize;
        Point3 sign[8]={{-h,-h,0.f},{-h,2*h,0.f},{.5f*h,2*h,0.f},{h,1.5f*h,0.f},{h,.5f*h,0.f},
                        {.5f*h,0.f,0.f},{-h,0.f,0.f}};
        window.polyline(7,sign,nullptr,nullptr,FALSE,nullptr);
    } else if (Type()==Kind::StopLine || Type()==Kind::SpeedLimiter || Type()==Kind::TrafficLight) {
        DirectionMark(window,center+forward*(.65f*y),forward,.32f*markSize,.38f*markSize);
        if (Type()==Kind::StopLine) {
            Point3 bar[3]={center+Point3(-x,-.45f*y,0.f),center+Point3(x,-.45f*y,0.f)};
            window.polyline(2,bar,nullptr,nullptr,FALSE,nullptr);
            window.text(&center,_M("STOP"));
        } else if (Type()==Kind::SpeedLimiter && block_) {
            wchar_t label[48];
            swprintf_s(label,L"%.1f km/h",double(block_->GetFloat(helper::Speed,t)));
            window.text(&center,label);
        }
    }
    if (Type() == Kind::BusStop) {
        const float side=block_ && block_->GetInt(helper::Reverse,t)?-1.f:1.f;
        const float reach=y+2.f*width;
        Point3 outline[5]={{0.f,-reach,0.f},{side*width,-y,0.f},{side*width,y,0.f},{0.f,reach,0.f}};
        window.polyline(4,outline,nullptr,nullptr,TRUE,nullptr);
        DirectionMark(window,Point3(side*x,.6f*markSize,0.f),forward,.6f*markSize,.6f*markSize);
    }
    if (Type() == Kind::TrafficLight) {
        const float top = size.x * kSignalHeight;
        const float bottom = top * .56f;
        const float head = std::min(x*.45f,(top-bottom)*.5f);
        Point3 post[3] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, bottom}};
        Point3 headFrame[5] = {{-head, 0.0f, bottom}, {head, 0.0f, bottom},
                              {head, 0.0f, top}, {-head, 0.0f, top}};
        window.polyline(2, post, nullptr, nullptr, FALSE, nullptr);
        window.polyline(4, headFrame, nullptr, nullptr, TRUE, nullptr);
        if (block_) SignalLamp(window,Point3(0.f,0.f,(top+bottom)*.5f),head*.8f,SignalGreenAt(block_,t));
    }
    if (size.z > 0.0f) {
        Point3 roof[5] = {{-x, -y, size.z}, {x, -y, size.z}, {x, y, size.z}, {-x, y, size.z}};
        window.polyline(4, roof, nullptr, nullptr, TRUE, nullptr);
        for (int i = 0; i < 4; ++i) {
            Point3 upright[3] = {footprint[i], roof[i]};
            window.polyline(2, upright, nullptr, nullptr, FALSE, nullptr);
        }
    }
}

int TrafficHelper::Display(TimeValue t, INode* node, ViewExp* view, int) {
    if (!view || !view->IsAlive()) return 0;
    GraphicsWindow* window = view->getGW();
    if (!window) return 0;
    Point3 color = node->Selected() ? Point3(1.0f, 1.0f, 1.0f) : Point3(Color(node->GetWireColor()));
    if (Type() == Kind::TrafficLight && block_ && !node->Selected() && !node->IsFrozen()) {
        color = SignalGreenAt(block_,t) ? Point3(.22f, .8f, .5f) : Point3(.95f, .24f, .19f);
    }
    window->setColor(LINE_COLOR, color);
    window->setColor(TEXT_COLOR, color);
    DrawShape(t, node, *window);
    return 0;
}

int TrafficHelper::HitTest(TimeValue t, INode* node, int type, int crossing, int,
                           IPoint2* point, ViewExp* view) {
    if (!view || !view->IsAlive()) return FALSE;
    GraphicsWindow* window = view->getGW();
    if (!window) return FALSE;
    HitRegion region;
    MakeHitRegion(region, type, crossing, 4, point);
    const DWORD limits = window->getRndLimits();
    window->setRndLimits((limits | GW_PICK) & ~GW_ILLUM);
    window->setHitRegion(&region);
    window->clearHitCode();
    DrawShape(t, node, *window);
    const int hit = window->checkHitCode();
    window->setRndLimits(limits);
    return hit;
}

bool TrafficHelper::ReadLegacyChunk(ILoad* load) {
    const uint64_t length = load->CurChunkLength();
    if (length > std::numeric_limits<ULONG>::max() || motion_.legacyBytes) return false;
    try {
        auto bytes = std::make_shared<std::vector<std::byte>>(static_cast<size_t>(length));
        if (length && !ReadBytes(load, bytes->data(), static_cast<ULONG>(length))) return false;
        // The vendor stream has 21 length-prefixed curves. Empty streams and
        // streams with all curve lengths zero have no motion to evaluate.
        const bool untraced = bytes->empty() || (bytes->size() == 21 * sizeof(uint32_t)
            && std::all_of(bytes->begin(), bytes->end(), [](std::byte value) { return value == std::byte{}; }));
        if (!untraced) {
            motion_.legacyMotion = DecodeLegacyMotion(*bytes);
            if (!motion_.legacyMotion) return false;
        }
        motion_.legacyBytes = std::move(bytes);
        return true;
    } catch (const std::bad_alloc&) {
        return false;
    }
}

bool TrafficHelper::ReadRigCurvesChunk(ILoad* load) {
    const uint64_t length = load->CurChunkLength();
    uint32_t version = 0;
    if (motion_.curves || length <= sizeof(version) || length - sizeof(version) > kRigCurveMaxBytes
        || !ReadValue(load, version) || version != kRigCurvesVersion) return false;
    try {
        std::vector<std::byte> bytes(static_cast<size_t>(length - sizeof(version)));
        if (!ReadBytes(load, bytes.data(), static_cast<ULONG>(bytes.size()))) return false;
        motion_.curves = DecodeRigCurves(std::move(bytes));
        return bool(motion_.curves);
    } catch (const std::bad_alloc&) {
        return false;
    }
}

IOResult TrafficHelper::Load(ILoad* load) {
    IOResult status = HelperObject::Load(load);
    if (status != IO_OK) return status;
    while ((status = load->OpenChunk()) == IO_OK) {
        bool okay = true;
        if (Type() == Kind::Vehicle) {
            if (load->CurChunkID() == kVendorMotion) okay = ReadLegacyChunk(load);
            if (load->CurChunkID() == kRigCurves) okay = ReadRigCurvesChunk(load);
        }
        const IOResult closed = load->CloseChunk();
        if (!okay) return IO_ERROR;
        if (closed != IO_OK) return closed;
    }
    if (status != IO_END) return status;
    if (Type() == Kind::Vehicle) InitializeActor();
    return IO_OK;
}

IOResult TrafficHelper::Save(ISave* save) {
    const IOResult status = HelperObject::Save(save);
    if (status != IO_OK) return status;
    if (motion_.legacyBytes) {
        save->BeginChunk(kVendorMotion);
        const bool okay = motion_.legacyBytes->empty()
            || WriteBytes(save, motion_.legacyBytes->data(), static_cast<ULONG>(motion_.legacyBytes->size()));
        save->EndChunk();
        if (!okay) return IO_ERROR;
    }
    if (motion_.curves) {
        const auto bytes = RigCurveBytes(*motion_.curves);
        save->BeginChunk(kRigCurves);
        const bool okay = WriteValue(save, kRigCurvesVersion)
            && WriteBytes(save, bytes.data(), static_cast<ULONG>(bytes.size()));
        save->EndChunk();
        if (!okay) return IO_ERROR;
    }
    return IO_OK;
}

struct FallbackBinding {
    uint64_t generation = 0;
    int32_t index = 0;
    Rows offset{};
};

struct MotionState {
    bool overrideVendor = false;
    bool nativeRest = false;
    bool useRigCurves = false;
    bool useOwnerOffsets = false;
    PreparedMotion motion;
    std::optional<FallbackBinding> fallbackBinding;
};

class PartController final : public Parameters<Control> {
public:
    explicit PartController(BOOL loading) : Parameters(partDesc) {
        if (!loading) {
            state_.useOwnerOffsets = true;
            block_->SetValue(part::Offset, 0, Matrix3());
        }
    }

    SClass_ID SuperClassID() override { return CTRL_MATRIX3_CLASS_ID; }
    BOOL IsLeaf() override { return TRUE; }
    BOOL IsKeyable() override { return FALSE; }
    BOOL IsAnimated() override { return state_.motion || (block_ && block_->GetINode(part::Rig)); }
    void Copy(Control* from) override;
    void GetValue(TimeValue t, void* value, Interval& valid, GetSetMethod method) override;
    void SetValue(TimeValue, void* value, int, GetSetMethod method) override;
    RefTargetHandle Clone(RemapDir& remap) override {
        auto* copy = new PartController(TRUE);
        CloneParams(copy, remap);
        copy->state_ = state_;
        return copy;
    }
    IOResult Load(ILoad* load) override;
    IOResult Save(ISave* save) override;
    bool Bind(INode* rig, int index, const Matrix3& offset, bool nativeOffsets);
    bool Read(PartInfo& result, TimeValue t, Interval& valid, Point3 (&wheels)[3], int& axles,
              const NodeMotionState** fallback = nullptr);
    bool SetMotion(PreparedMotion motion, const PartInfo* expected);
    bool UseRigCurves(TimeValue t);
    void ApplyMotion(MotionState state) {
        state_ = std::move(state);
        NotifyDependents(FOREVER, PART_TM, REFMSG_CHANGE);
    }
    MotionState State() const { return state_; }

private:
    bool ReadMotionChunk(ILoad* load, MotionState& state);
    MotionState state_;
};

class RestorePartMotion final : public RestoreObj {
public:
    explicit RestorePartMotion(PartController& controller)
        : controller_(controller), before_(controller.State()) {}

    void Restore(int isUndo) override {
        if (isUndo) after_ = controller_.State();
        controller_.ApplyMotion(before_);
    }
    void Redo() override { controller_.ApplyMotion(after_); }
    MSTR Description() override { return _M("OpenTraffic motion"); }

private:
    PartController& controller_;
    MotionState before_;
    MotionState after_;
};

class RestoreNativeOwnerOffsets final : public PostLoadCallback {
public:
    explicit RestoreNativeOwnerOffsets(PartController& controller) : controller_(controller) {}

    // Max attaches saved custom attributes at priority 6.
    int Priority() override { return 7; }
    void proc(ILoad*) override {
        const std::unique_ptr<RestoreNativeOwnerOffsets> cleanup(this);
        auto* block = controller_.GetParamBlock(0);
        auto* owner = block ? block->GetINode(part::Rig) : nullptr;
        auto* object = owner ? owner->GetObjectRef() : nullptr;
        if (object && KindOf(object->FindBaseObject()) == Kind::Vehicle && !NodeFallback(owner))
            SetRigNodeSetup(owner, true);
    }

private:
    PartController& controller_;
};

bool PartController::Bind(INode* rig, int index, const Matrix3& offset, bool nativeOffsets) {
    if (!rig || !rig->GetObjectRef() || KindOf(rig->GetObjectRef()->FindBaseObject()) != Kind::Vehicle
        || index < 0 || index > 6) return false;
    state_.nativeRest = nativeOffsets;
    state_.overrideVendor = !nativeOffsets;
    state_.useOwnerOffsets = false;
    return block_->SetValue(part::Rig, 0, rig)
        && block_->SetValue(part::Index, 0, index)
        && block_->SetValue(part::Offset, 0, offset);
}

bool PartController::Read(PartInfo& result, TimeValue t, Interval& valid, Point3 (&wheels)[3], int& axles,
                          const NodeMotionState** fallback) {
    if (!block_) return false;
    INode* rig = block_->GetINode(part::Rig, t, valid);
    if (!rig || !rig->GetObjectRef()) return false;
    Object* base = rig->GetObjectRef()->FindBaseObject();
    if (KindOf(base) != Kind::Vehicle) return false;
    IParamBlock2* params = Params(base);
    if (!params) return false;
    const int index = block_->GetInt(part::Index, t, valid);
    axles = params->GetInt(vehicle::AxleCount, t, valid);
    if (axles < 2 || axles > 3 || index < 0 || index > 2 * axles) return false;
    const int wheelCount = std::min(3, params->Count(vehicle::WheelPosition));
    for (int i = 0; i < wheelCount; ++i) wheels[i] = params->GetPoint3(vehicle::WheelPosition, t, valid, i);
    if (index && (index - 1) / 2 >= wheelCount) return false;
    const auto* attribute = NodeFallback(rig);
    const auto* fallbackState = attribute ? &attribute->State() : nullptr;
    if (fallback) *fallback = fallbackState;
    const bool nativeOffsets = state_.nativeRest || (state_.useOwnerOffsets && fallbackState
        && fallbackState->motion.nativeOffsets);
    const Matrix3 offset = block_->GetMatrix3(part::Offset, t, valid);
    Matrix3 rest = offset;
    if (!nativeOffsets && index) {
        Point3 center = wheels[(index - 1) / 2];
        if (index % 2) center.x = -center.x;
        rest.SetTrans(rest.GetTrans() + center);
    }
    result = PartInfo{rig, index, rest, offset,
        !state_.overrideVendor && (!fallbackState || !fallbackState->motion.curves), nativeOffsets,
        state_.useOwnerOffsets};
    return true;
}

void PartController::Copy(Control* from) {
    if (!from || !block_ || block_->GetINode(part::Rig)) return;
    Matrix3 local;
    Interval valid = FOREVER;
    from->GetValue(GetCOREInterface()->GetTime(), &local, valid, CTRL_RELATIVE);
    block_->SetValue(part::Offset, 0, local);
}

void PartController::SetValue(TimeValue t, void* value, int, GetSetMethod) {
    if (!value || !block_ || block_->GetINode(part::Rig)) return;
    const auto& packet = *static_cast<const SetXFormPacket*>(value);
    if (packet.command == XFORM_SET) {
        block_->SetValue(part::Offset, t, packet.tmAxis * Inverse(packet.tmParent));
    }
}

template<typename PoseAt>
Matrix3 EvaluateTrack(TimeValue t, TimeValue start, TimeValue step, size_t count, PoseAt poseAt) {
    const int64_t elapsed = static_cast<int64_t>(t) - start;
    if (elapsed <= 0) return poseAt(0);
    const auto index = static_cast<size_t>(elapsed / step);
    if (index >= count - 1) return poseAt(count - 1);
    const int64_t remainder = elapsed % step;
    const Matrix3 firstPose = poseAt(index);
    if (!remainder) return firstPose;
    const float alpha = static_cast<float>(remainder) / static_cast<float>(step);
    const Matrix3 nextPose = poseAt(index + 1);
    AffineParts first, next, blended;
    decomp_affine(firstPose, &first);
    decomp_affine(nextPose, &next);
    blended.t = first.t + (next.t - first.t) * alpha;
    blended.q = Slerp(first.q, next.q, alpha);
    blended.u = Slerp(first.u, next.u, alpha);
    blended.k = first.k + (next.k - first.k) * alpha;
    blended.f = alpha < .5f ? first.f : next.f;
    Matrix3 matrix;
    comp_affine(blended, matrix);
    return matrix;
}

Matrix3 EvaluateMotion(const Motion& motion, TimeValue t) {
    return EvaluateTrack(t, motion.start, motion.step, motion.world.size(),
        [&motion](size_t sample) { return motion.world[sample]; });
}

Matrix3 EvaluateFallback(const FallbackMotion& motion, const PartInfo& result, int axles, TimeValue t) {
    Matrix3 offset = result.offset;
    if (result.index) {
        const int axle = (result.index - 1) / 2;
        const bool left = result.index % 2 != 0;
        Point3 center = motion.wheels[axle];
        if (left) center.x = -center.x;
        if (!result.nativeOffsets) {
            Point3 binding = motion.bindingWheels[axle];
            if (left) binding.x = -binding.x;
            offset.SetTrans(offset.GetTrans() + binding);
        }
        offset *= TransMatrix(-center);
    }
    return EvaluateTrack(t, motion.start, motion.step, motion.count, [&](size_t sample) {
        const auto tick = static_cast<TimeValue>(motion.start + static_cast<int64_t>(sample) * motion.step);
        Matrix3 pose;
        LegacyPose(RigCurveMotion(*motion.curves), tick, result.index, offset, motion.wheels, axles, pose);
        return pose;
    });
}

void PartController::GetValue(TimeValue t, void* value, Interval& valid, GetSetMethod method) {
    auto& incoming = *static_cast<Matrix3*>(value);
    PartInfo result;
    Point3 wheels[] = {Point3(0, 0, 0), Point3(0, 0, 0), Point3(0, 0, 0)};
    int axles = 0;
    const NodeMotionState* fallback = nullptr;
    const bool oldMotion = state_.motion && !state_.fallbackBinding;
    bool readBinding = true;
    if (oldMotion) {
        INode* owner = block_ ? block_->GetINode(part::Rig, t, valid) : nullptr;
        const auto* attribute = owner ? NodeFallback(owner) : nullptr;
        readBinding = attribute && attribute->State().motion.curves;
    }
    const bool bound = readBinding && Read(result, t, valid, wheels, axles, &fallback);
    if (bound && fallback && fallback->motion.curves) {
        const auto& binding = state_.fallbackBinding;
        const bool exact = state_.motion && binding && binding->generation == fallback->generation
            && binding->index == result.index && binding->offset == ToRows(result.offset)
            && block_->GetINode(kTraceRig, t, valid) == result.rig;
        incoming = exact ? EvaluateMotion(*state_.motion, t)
            : EvaluateFallback(fallback->motion, result, axles, t);
        valid &= Interval(t, t);
        return;
    }
    if (oldMotion) {
        incoming = EvaluateMotion(*state_.motion, t);
        valid &= Interval(t, t);
        return;
    }
    if (bound) {
        const bool retargeted = state_.fallbackBinding && block_->GetINode(kTraceRig, t, valid) != result.rig;
        if (state_.useRigCurves || retargeted || (!state_.nativeRest && !state_.overrideVendor)) {
            auto* helper = static_cast<TrafficHelper*>(result.rig->GetObjectRef()->FindBaseObject());
            const LegacyMotion* motion = helper->CurrentMotion(state_.useRigCurves);
            Matrix3 offset = result.offset;
            if (result.nativeOffsets && result.index) {
                Point3 center = wheels[(result.index - 1) / 2];
                if (result.index % 2) center.x = -center.x;
                offset.SetTrans(offset.GetTrans() - center);
            }
            if (motion && LegacyPose(*motion, t, result.index, offset, wheels, axles, incoming)) {
                valid &= Interval(t, t);
                return;
            }
        }
        incoming = result.rest * result.rig->GetNodeTM(t, &valid);
        return;
    }
    const Matrix3 rest = block_ ? block_->GetMatrix3(part::Offset, t, valid) : Matrix3();
    incoming = method == CTRL_RELATIVE ? rest * incoming : rest;
}

bool PartController::SetMotion(PreparedMotion motion, const PartInfo* expected) {
    MotionState next = state_;
    next.overrideVendor = true;
    next.useRigCurves = false;
    next.motion = std::move(motion);
    next.fallbackBinding.reset();
    INode* owner = nullptr;
    if (next.motion) {
        PartInfo current;
        const NodeMotionState* fallback = nullptr;
        Interval valid = FOREVER;
        Point3 wheels[] = {Point3(0, 0, 0), Point3(0, 0, 0), Point3(0, 0, 0)};
        int axles = 0;
        if (!expected || !Read(current, GetCOREInterface()->GetTime(), valid, wheels, axles, &fallback)
            || !fallback || !fallback->motion.curves || current.rig != expected->rig
            || current.index != expected->index || ToRows(current.offset) != ToRows(expected->offset))
            return false;
        owner = current.rig;
        next.fallbackBinding = FallbackBinding{fallback->generation, current.index, ToRows(current.offset)};
    }
    if (block_->GetINode(kTraceRig) != owner && !block_->SetValue(kTraceRig, 0, owner)) return false;
    if (theHold.Holding()) theHold.Put(new RestorePartMotion(*this));
    ApplyMotion(std::move(next));
    return true;
}

bool PartController::UseRigCurves(TimeValue t) {
    PartInfo result;
    Interval valid = FOREVER;
    Point3 wheels[] = {Point3(0, 0, 0), Point3(0, 0, 0), Point3(0, 0, 0)};
    int axles = 0;
    if (!Read(result, t, valid, wheels, axles)) return false;
    auto* helper = static_cast<TrafficHelper*>(result.rig->GetObjectRef()->FindBaseObject());
    if (!helper->Curves()) return false;
    if (state_.useRigCurves) {
        NotifyDependents(FOREVER, PART_TM, REFMSG_CHANGE);
        return true;
    }
    if (theHold.Holding()) theHold.Put(new RestorePartMotion(*this));
    MotionState next = state_;
    next.overrideVendor = true;
    next.useRigCurves = true;
    next.motion.reset();
    next.fallbackBinding.reset();
    if (block_->GetINode(kTraceRig) && !block_->SetValue(kTraceRig, 0, static_cast<INode*>(nullptr)))
        return false;
    ApplyMotion(std::move(next));
    return true;
}

bool PartController::ReadMotionChunk(ILoad* load, MotionState& state) {
    std::array<uint32_t, 2> settings{};
    int32_t start = 0;
    int32_t step = 0;
    uint32_t count = 0;
    if (load->CurChunkLengthRemaining() < sizeof(settings) + sizeof(start) + sizeof(step) + sizeof(count)
        || !ReadValue(load, settings) || (settings[1] & ~15u)
        || !ReadValue(load, start) || !ReadValue(load, step) || !ReadValue(load, count)
        || (count ? !MotionRangeFits(start, step, count) : step != 0)) {
        return false;
    }
    const uint64_t size = load->CurChunkLengthRemaining();
    if (!part_cache::PayloadLengthFits(settings[0], count, size)) return false;
    state.nativeRest = (settings[1] & 1u) != 0;
    state.overrideVendor = (settings[1] & 2u) != 0;
    state.useRigCurves = (settings[1] & 4u) != 0;
    state.useOwnerOffsets = (settings[1] & 8u) != 0;
    if (state.useRigCurves && (!state.overrideVendor || count)) return false;
    if (!count) return true;
    try {
        auto motion = std::make_shared<Motion>();
        motion->start = start;
        motion->step = step;
        // Grow compressed caches as samples arrive instead of allocating the
        // full decoded size from a count in an unvalidated payload.
        motion->world.reserve(static_cast<size_t>(size / sizeof(Rows)));
        if (!part_cache::ReadPayload(settings[0], count, size,
                [load](void* data, size_t bytes) { return ReadBytes(load, data, static_cast<ULONG>(bytes)); },
                [&](const Rows& rows) { motion->world.push_back(FromRows(rows)); })) return false;
        state.motion = std::move(motion);
        return true;
    } catch (const std::bad_alloc&) {
        return false;
    }
}

IOResult PartController::Load(ILoad* load) {
    IOResult status = Control::Load(load);
    if (status != IO_OK) return status;
    MotionState incoming;
    bool read = false;
    while ((status = load->OpenChunk()) == IO_OK) {
        bool okay = true;
        if (load->CurChunkID() == kPartMotion) {
            okay = !read && ReadMotionChunk(load, incoming);
            read = true;
        } else if (load->CurChunkID() == kFallbackBinding) {
            uint32_t version = 0;
            FallbackBinding binding;
            okay = !incoming.fallbackBinding && ReadValue(load, version) && version == kFallbackVersion
                && ReadValue(load, binding.generation) && binding.generation
                && ReadValue(load, binding.index) && binding.index >= 0 && binding.index <= 6
                && ReadValue(load, binding.offset) && load->CurChunkLengthRemaining() == 0
                && std::all_of(binding.offset.begin(), binding.offset.end(), [](float v) { return std::isfinite(v); });
            if (okay) incoming.fallbackBinding = binding;
        }
        const IOResult closed = load->CloseChunk();
        if (!okay) return IO_ERROR;
        if (closed != IO_OK) return closed;
    }
    if (status != IO_END) return status;
    if (incoming.fallbackBinding && (!incoming.motion || !incoming.overrideVendor)) return IO_ERROR;
    state_ = std::move(incoming);
    if (state_.nativeRest) load->RegisterPostLoadCallback(new RestoreNativeOwnerOffsets(*this));
    return IO_OK;
}

IOResult PartController::Save(ISave* save) {
    const IOResult status = Control::Save(save);
    if (status != IO_OK || (!state_.nativeRest && !state_.overrideVendor && !state_.useOwnerOffsets
        && !state_.motion)) return status;
    const int32_t start = state_.motion ? state_.motion->start : 0;
    const int32_t step = state_.motion ? state_.motion->step : 0;
    if (state_.motion && !MotionRangeFits(start, step, state_.motion->world.size())) return IO_ERROR;
    const uint32_t count = state_.motion ? static_cast<uint32_t>(state_.motion->world.size()) : 0;
    const auto rowAt = [this](uint32_t i) { return ToRows(state_.motion->world[i]); };
    const uint32_t version = part_cache::VersionFor(count, rowAt);
    const uint32_t flags = (state_.nativeRest ? 1u : 0u) | (state_.overrideVendor ? 2u : 0u)
        | (state_.useRigCurves ? 4u : 0u) | (state_.useOwnerOffsets ? 8u : 0u);
    const std::array settings{version, flags};
    save->BeginChunk(kPartMotion);
    bool okay = WriteValue(save, settings) && WriteValue(save, start)
        && WriteValue(save, step) && WriteValue(save, count)
        && part_cache::WritePayload(version, count, rowAt,
            [save](const void* data, size_t bytes) { return WriteBytes(save, data, static_cast<ULONG>(bytes)); });
    save->EndChunk();
    if (okay && state_.fallbackBinding) {
        const auto& binding = *state_.fallbackBinding;
        save->BeginChunk(kFallbackBinding);
        okay = WriteValue(save, kFallbackVersion) && WriteValue(save, binding.generation)
            && WriteValue(save, binding.index) && WriteValue(save, binding.offset);
        save->EndChunk();
    }
    return okay ? IO_OK : IO_ERROR;
}

void* Descriptor::Create(BOOL loading) {
    if (kind_ == Kind::Road || kind_ == Kind::Cross) return new RoadModifier(*this, loading);
    if (kind_ == Kind::Part) return new PartController(loading);
    return new TrafficHelper(*this, loading);
}

} // namespace

void SetClassModule(HINSTANCE module) { moduleHandle = module; }
int ClassCount() { return static_cast<int>(descriptors.size()) + 1; }

ClassDesc* ClassAt(int index) {
    if (index == descriptors.size()) return &fallbackDesc;
    return index >= 0 && index < static_cast<int>(descriptors.size()) ? descriptors[index] : nullptr;
}

Class_ID ClassId(Kind kind) {
    const auto desc = DescriptorFor(kind);
    return desc ? desc->ClassID() : Class_ID();
}

SClass_ID SuperClass(Kind kind) {
    const auto desc = DescriptorFor(kind);
    return desc ? desc->SuperClassID() : 0;
}

Kind KindOf(Animatable* object) {
    if (object) {
        const Class_ID id = object->ClassID();
        for (auto* desc : descriptors) {
            if (desc->ClassID() == id && desc->SuperClassID() == object->SuperClassID()) return desc->kind();
        }
    }
    return Kind::None;
}

IParamBlock2* Params(Animatable* object) {
    return KindOf(object) == Kind::None ? nullptr : object->GetParamBlockByID(kParams);
}

ReferenceTarget* Create(Kind kind) {
    auto* desc = DescriptorFor(kind);
    return desc ? static_cast<ReferenceTarget*>(desc->Create(FALSE)) : nullptr;
}

bool SignalGreenAt(IParamBlock2* block, TimeValue t) {
    if (block->GetInt(helper::SignalMode,t)) return block->GetFloat(helper::SignalInput,t) > 50.0f;
    const int slot = SignalSlot(t,block->GetInt(helper::SignalPeriod,t));
    return slot < block->Count(helper::SignalDiagram) && block->GetInt(helper::SignalDiagram,t,slot);
}

void ControlFootprint(Kind kind, float width, float length, Point3& localCenter,
                      float& fullWidth, float& fullLength) {
    localCenter = Point3(kind == Kind::BusStop ? width * .5f : 0.0f, 0.0f, 0.0f);
    const bool halfExtents = kind == Kind::StopLine || kind == Kind::Obstacle
        || kind == Kind::SpeedLimiter || kind == Kind::TrafficLight;
    fullWidth = halfExtents ? 2 * width : width;
    fullLength = halfExtents ? 2 * length : length;
}

bool ReadPart(INode* node, PartInfo& result) {
    Control* controller = node ? node->GetTMController() : nullptr;
    if (KindOf(controller) != Kind::Part) return false;
    Interval valid = FOREVER;
    Point3 wheels[] = {Point3(0, 0, 0), Point3(0, 0, 0), Point3(0, 0, 0)};
    int axles = 0;
    return static_cast<PartController*>(controller)->Read(result, GetCOREInterface()->GetTime(), valid, wheels, axles);
}

Control* NewPartController(INode* rig, int index, const Matrix3& storedOffset, bool nativeOffsets) {
    auto* controller = new PartController(FALSE);
    if (controller->Bind(rig, index, storedOffset, nativeOffsets)) return controller;
    controller->DeleteThis();
    return nullptr;
}

bool ArchivedPose(INode* rig, TimeValue t, Matrix3& world) {
    Object* object = rig ? rig->GetObjectRef() : nullptr;
    Object* base = object ? object->FindBaseObject() : nullptr;
    if (KindOf(base) != Kind::Vehicle) return false;
    const LegacyMotion* motion = static_cast<TrafficHelper*>(base)->CurrentMotion();
    const Point3 wheels[] = {Point3(0, 0, 0), Point3(0, 0, 0), Point3(0, 0, 0)};
    return motion && LegacyPose(*motion, t, 0, Matrix3(), wheels, 0, world);
}

RandGenerator& UtilityTraceRandom() {
    static RandGenerator random;
    if (!random.Valid()) random.srand(1);
    return random;
}

bool ReadRigActorState(INode* rig, DriveActorState& state) {
    Object* object = rig ? rig->GetObjectRef() : nullptr;
    Object* base = object ? object->FindBaseObject() : nullptr;
    if (KindOf(base) != Kind::Vehicle) return false;
    const auto& saved = static_cast<TrafficHelper*>(base)->ActorState();
    if (!saved) return false;
    state = *saved;
    return true;
}

void StoreRigActorState(INode* rig, const DriveActorState& state) {
    Object* object = rig ? rig->GetObjectRef() : nullptr;
    Object* base = object ? object->FindBaseObject() : nullptr;
    if (KindOf(base) == Kind::Vehicle)
        static_cast<TrafficHelper*>(base)->SetActorState(state);
}

bool SetRigCurves(INode* rig, PreparedRigCurves curves, bool nativeOffsets) {
    Object* object = rig ? rig->GetObjectRef() : nullptr;
    Object* base = object ? object->FindBaseObject() : nullptr;
    if (KindOf(base) != Kind::Vehicle) return false;
    if (nativeOffsets) {
        if (!SetRigNodeSetup(rig, true)) return false;
    } else {
        ClearFallbackMotion(rig);
    }
    static_cast<TrafficHelper*>(base)->SetCurves(std::move(curves));
    return true;
}

bool ClearRigMotion(INode* rig) {
    Object* object = rig ? rig->GetObjectRef() : nullptr;
    Object* base = object ? object->FindBaseObject() : nullptr;
    if (KindOf(base) != Kind::Vehicle) return false;
    ClearFallbackMotion(rig);
    static_cast<TrafficHelper*>(base)->SetMotion({});
    return true;
}

bool UseRigCurves(INode* boundNode) {
    Control* controller = boundNode ? boundNode->GetTMController() : nullptr;
    if (KindOf(controller) != Kind::Part
        || !static_cast<PartController*>(controller)->UseRigCurves(GetCOREInterface()->GetTime())) return false;
    boundNode->InvalidateTreeTM();
    return true;
}

bool SetFallbackMotion(INode* rig, FallbackMotion motion) {
    Object* object = rig ? rig->GetObjectRef() : nullptr;
    Object* base = object ? object->FindBaseObject() : nullptr;
    if (KindOf(base) != Kind::Vehicle || !motion.curves
        || !MotionRangeFits(motion.start, motion.step, motion.count)) return false;
    auto* attribute = EnsureNodeFallback(rig);
    if (!attribute) return false;
    const uint64_t generation = attribute->State().generation;
    if (generation == std::numeric_limits<uint64_t>::max()) return false;
    attribute->SetState(rig, {std::move(motion), generation + 1});
    return true;
}

bool SetRigNodeSetup(INode* rig, bool nativeOffsets) {
    auto* attribute = nativeOffsets ? EnsureNodeFallback(rig) : NodeFallback(rig);
    if (!attribute) return !nativeOffsets;
    const auto& state = attribute->State();
    if (state.motion.curves || state.motion.nativeOffsets != nativeOffsets) {
        FallbackMotion motion;
        motion.nativeOffsets = nativeOffsets;
        attribute->SetState(rig, {std::move(motion), state.generation});
    }
    return true;
}

bool RigUsesNativeOffsets(INode* rig) {
    const auto* attribute = NodeFallback(rig);
    return attribute && attribute->State().motion.nativeOffsets;
}

bool MotionRangeFits(TimeValue start, TimeValue step, size_t count) {
    if (!count || step <= 0 || count > std::numeric_limits<uint32_t>::max()
        || count > std::vector<Matrix3>().max_size()) return false;
    const int64_t duration = static_cast<int64_t>(std::numeric_limits<TimeValue>::max()) - start;
    return count - 1 <= static_cast<uint64_t>(duration / step);
}

bool SetPartMotion(INode* node, PreparedMotion motion, const PartInfo* expected) {
    Control* controller = node ? node->GetTMController() : nullptr;
    if (KindOf(controller) != Kind::Part) return false;
    if (motion && !MotionRangeFits(motion->start, motion->step, motion->world.size())) {
        return false;
    }
    if (!static_cast<PartController*>(controller)->SetMotion(std::move(motion), expected)) return false;
    node->InvalidateTreeTM();
    return true;
}

} // namespace ct
