#include "bake.h"
#include "viewport_guides.h"
#include "classes.h"
#include "scene.h"
#include "resources.h"
#include "opentraffic_version.h"
#include <custcont.h>
#include <utilapi.h>
#include <limits>

static_assert(MAX_RELEASE == OPENTRAFFIC_MAX_RELEASE, "The SDK does not match OPENTRAFFIC_MAX_YEAR.");

namespace {
HINSTANCE module;
HWND setupPage, copyPage, simulationPage, bakePage;
int vehicleType = 0, copyDirection = 1, copyCount = 1, firstFrame = 0, lastFrame = 100;
bool haveRange = false;

void refreshStatus() {
    if (simulationPage) {
        SetDlgItemText(simulationPage, IDC_STATUS, ct::Status());
        INode* surface = ct::CurrentSurface();
        const auto label=surface ? surface->GetName() : L"Pick surface";
        SetDlgItemText(simulationPage, IDC_SURFACE, label);
        if (auto* button=GetICustButton(GetDlgItem(simulationPage,IDC_SURFACE))) {
            button->SetTooltip(true,surface ? label : L"Pick the road surface in the viewport");
            ReleaseICustButton(button);
        }
    }
}
int spinner(HWND panel, int id) {
    auto* value = GetISpinner(GetDlgItem(panel, id));
    if (!value) return 0;
    int result = value->GetIVal();
    ReleaseISpinner(value);
    return result;
}
void makeSpinner(HWND panel, int spin, int edit, int lo, int hi, int value) {
    if (auto* ptr = SetupIntSpinner(panel, spin, edit, lo, hi, value)) ReleaseISpinner(ptr);
}
void makeTimeSpinner(HWND panel,int spin,int edit,int frame) {
    if (auto* s=GetISpinner(GetDlgItem(panel,spin))) {
        s->LinkToEdit(GetDlgItem(panel,edit),EDITTYPE_TIME);
        s->SetLimits(std::numeric_limits<int>::min()+1,std::numeric_limits<int>::max()-1);
        s->SetScale(float(GetTicksPerFrame()));
        s->SetValue(frame*GetTicksPerFrame(),FALSE);
        ReleaseISpinner(s);
    }
}
class PickSurfaceMode final : public PickModeCallback, public PickNodeCallback {
public:
    BOOL Filter(INode* n) override {
        if (!n) return FALSE;
        auto obj = n->EvalWorldState(GetCOREInterface()->GetTime()).obj;
        return obj && obj->CanConvertToType(Class_ID(TRIOBJ_CLASS_ID,0));
    }
    BOOL HitTest(IObjParam* ip, HWND w, ViewExp*, IPoint2 m, int) override { return ip->PickNode(w,m,this) != nullptr; }
    BOOL Pick(IObjParam*, ViewExp* view) override { return PickAnimatable(view->GetClosestHit()); }
    BOOL PickAnimatable(Animatable* a) override {
        if (!a || a->SuperClassID() != BASENODE_CLASS_ID) return FALSE;
        int result = ct::PickSurface(static_cast<INode*>(a));
        refreshStatus();
        return result > 0;
    }
    PickNodeCallback* GetFilter() override { return this; }
    BOOL RightClick(IObjParam*, ViewExp*) override { return TRUE; }
} picker;

// Both the rollup and in-process commands read the active utility's controls.
int utilityAction(int id) {
    if (!setupPage || !copyPage || !simulationPage) {
        ct::SetStatus(L"Open OpenTraffic in the Utilities panel.");
        return 0;
    }
    if (id >= IDC_CAR && id <= IDC_TRUCK) {
        vehicleType=id-IDC_CAR;
        CheckRadioButton(setupPage,IDC_CAR,IDC_TRUCK,id);
        return 1;
    }
    if (id >= IDC_LEFT && id <= IDC_BACK) {
        copyDirection=id-IDC_LEFT;
        CheckRadioButton(copyPage,IDC_LEFT,IDC_BACK,id);
        return 1;
    }
    int result=0;
    switch (id) {
    case IDC_SETUP: result=ct::SetUpVehicle(vehicleType); break;
    case IDC_COPY:
        copyCount=spinner(copyPage,IDC_COUNT_SPIN);
        result=ct::CopyVehicles(copyCount,copyDirection);
        break;
    case IDC_SURFACE: GetCOREInterface()->SetPickMode(&picker); return 1;
    case IDC_TRACE:
        firstFrame=spinner(simulationPage,IDC_START_SPIN)/GetTicksPerFrame();
        lastFrame=spinner(simulationPage,IDC_END_SPIN)/GetTicksPerFrame();
        result=ct::Trace(firstFrame,lastFrame);
        break;
    case IDC_RESET: result=ct::ResetTrace(); break;
    default: return -1;
    }
    refreshStatus();
    if (!result) GetCOREInterface()->DisplayTempPrompt(ct::Status(),10000);
    return result;
}

INT_PTR CALLBACK dialogProc(HWND w, UINT msg, WPARAM wp, LPARAM lp) {
    if (msg == WM_INITDIALOG) {
        switch (lp) {
        case IDD_SETUP: CheckRadioButton(w, IDC_CAR, IDC_TRUCK, IDC_CAR + vehicleType); break;
        case IDD_COPY:
            CheckRadioButton(w, IDC_LEFT, IDC_BACK, IDC_LEFT + copyDirection);
            makeSpinner(w, IDC_COUNT_SPIN, IDC_COUNT, 1, 1000, copyCount);
            break;
        case IDD_SIM:
            makeTimeSpinner(w, IDC_START_SPIN, IDC_START, firstFrame);
            makeTimeSpinner(w, IDC_END_SPIN, IDC_END, lastFrame);
            break;
        }
        return TRUE;
    }
    if (msg == WM_COMMAND) return utilityAction(LOWORD(wp))>=0;
    return FALSE;
}

class TrafficUtility final : public UtilityObj {
public:
    void BeginEditParams(Interface* ip, IUtil*) override {
        if (!haveRange) {
            firstFrame=ip->GetAnimRange().Start()/GetTicksPerFrame();
            lastFrame=ip->GetAnimRange().End()/GetTicksPerFrame();
            haveRange=true;
        }
        setupPage=ip->AddRollupPage(module,MAKEINTRESOURCE(IDD_SETUP),dialogProc,L"Vehicle Setup",IDD_SETUP);
        copyPage=ip->AddRollupPage(module,MAKEINTRESOURCE(IDD_COPY),dialogProc,L"Vehicle Copy",IDD_COPY);
        simulationPage=ip->AddRollupPage(module,MAKEINTRESOURCE(IDD_SIM),dialogProc,L"Simulation",IDD_SIM);
        bakePage=ct::AddBakeRollout(ip,module);
        refreshStatus();
    }
    void EndEditParams(Interface* ip, IUtil*) override {
        if (ip->GetCurPickMode()==&picker) ip->ClearPickMode();
        if (simulationPage) {
            firstFrame=spinner(simulationPage,IDC_START_SPIN)/GetTicksPerFrame();
            lastFrame=spinner(simulationPage,IDC_END_SPIN)/GetTicksPerFrame();
        }
        if (copyPage) copyCount=spinner(copyPage,IDC_COUNT_SPIN);
        for (auto page:{setupPage,copyPage,simulationPage,bakePage}) if (page) ip->DeleteRollupPage(page);
        setupPage=copyPage=simulationPage=bakePage=nullptr;
    }
    void DeleteThis() override {}
} utility;

class UtilityClass final : public ClassDesc2 {
public:
    int IsPublic() override { return TRUE; }
    void* Create(BOOL) override { return &utility; }
    const MCHAR* ClassName() override { return L"OpenTraffic"; }
    const MCHAR* NonLocalizedClassName() override { return L"OpenTraffic"; }
    const MCHAR* InternalName() override { return L"CityTraffic2"; }
    const MCHAR* Category() override { return L""; }
    SClass_ID SuperClassID() override { return UTILITY_CLASS_ID; }
    Class_ID ClassID() override { return Class_ID(1993309795u,1253845342u); }
    HINSTANCE HInstance() override { return module; }
} utilityClass;
}

BOOL WINAPI DllMain(HINSTANCE dll, DWORD reason, LPVOID) {
    if (reason==DLL_PROCESS_ATTACH) { module=dll; ct::SetClassModule(dll); DisableThreadLibraryCalls(dll); }
    return TRUE;
}
#define EXPORT extern "C" __declspec(dllexport)
EXPORT int LibInitialize() { ct::RegisterGuideDisplay(); return TRUE; }
EXPORT int LibShutdown() { ct::UnregisterGuideDisplay(); return TRUE; }
EXPORT const MCHAR* LibDescription() { return OPENTRAFFIC_DESCRIPTION_WIDE; }
EXPORT ULONG LibVersion() { return VERSION_3DSMAX; }
EXPORT int LibNumberClasses() { return ct::ClassCount()+1; }
EXPORT ClassDesc* LibClassDesc(int i) {
    if (i==ct::ClassCount()) return &utilityClass;
    return i>=0 && i<ct::ClassCount() ? ct::ClassAt(i) : nullptr;
}
// Scriptable equivalents of the utility actions. Call on the originating Max UI thread.
EXPORT int ctSetup(int type) { return ct::SetUpVehicle(type); }
EXPORT int ctCopy(int count,int direction,double spacing) { return ct::CopyVehicles(count,direction,spacing); }
EXPORT int ctSurface(unsigned long handle) {
    const int result=ct::PickSurface(GetCOREInterface()->GetINodeByHandle(handle));
    refreshStatus();
    return result;
}
EXPORT int ctTrace(int first,int last,int samples,unsigned seed) { return ct::Trace(first,last,samples,seed,false); }
EXPORT int ctReset() { return ct::ResetTrace(); }
EXPORT int ctBake(int active,int first,int last,int step,int linear,const wchar_t* group) {
    return ct::BakeSelection(active!=0,first,last,step,linear!=0,group,false);
}
EXPORT int ctUtilityCommand(int id) { return utilityAction(id); }
EXPORT const wchar_t* ctStatus() { return ct::Status(); }
