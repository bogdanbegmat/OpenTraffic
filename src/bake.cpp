#include "bake.h"
#include "bake_resources.h"
#include "scene.h"

#include <custcont.h>
#include <decomp.h>
#include <istdplug.h>
#include <triobj.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace ct {
namespace {
struct BakeError { const wchar_t* text; };

struct DeleteMax {
    template <class T> void operator()(T* object) const { if (object) object->DeleteThis(); }
};
template <class T> using Owned = std::unique_ptr<T,DeleteMax>;

struct Source {
    Owned<TriObject> mesh;
    std::wstring name;
    Mtl* material;
    DWORD color;
    int castShadows, receiveShadows;
    AffineParts offset;
    std::vector<Matrix3> world;
};

class BakeProgress {
    Interface& host;
    bool enabled;
    int last = -1;
public:
    BakeProgress(Interface& host, bool enabled) : host(host), enabled(enabled) {
        if (enabled) host.ProgressStart(L"CityTraffic bake animation", TRUE, nullptr, nullptr);
    }
    ~BakeProgress() { if (enabled) host.ProgressEnd(); }
    void update(int value) {
        if (!enabled) return;
        if (value != last) {
            host.ProgressUpdate(value, TRUE);
            last = value;
        }
        if (host.GetCancel()) throw BakeError{L"Bake canceled."};
    }
};

class BakeEdit {
    bool editing = true;
public:
    BakeEdit() { theHold.Begin(); }
    ~BakeEdit() { if (editing) theHold.Cancel(); }
    void commit() { theHold.Accept(L"CityTraffic bake animation"); editing = false; }
};

std::vector<TimeValue> bakeTimes(Interface& host,bool active,int first,int last,int step) {
    const auto frame=std::int64_t(GetTicksPerFrame());
    const auto range=host.GetAnimRange();
    const auto start=active ? std::int64_t(range.Start()) : frame*first;
    const auto end=active ? std::int64_t(range.End()) : frame*last;
    if (start>end || start<=std::numeric_limits<TimeValue>::min() || end>=std::numeric_limits<TimeValue>::max() || step<1)
        throw BakeError{L"Choose a valid bake range and a positive frame step."};
    const auto stride=frame*step;
    const auto count=(end-start)/stride+1;
    if (count>100000) throw BakeError{L"The bake range is too large. Increase the frame step or shorten the range."};
    std::vector<TimeValue> times;
    times.reserve(std::size_t(count));
    for (auto tick=start; tick<=end; tick+=stride) times.push_back(TimeValue(tick));
    return times;
}

Source capture(INode& node,Object& evaluated,TimeValue snapshotTime,const std::vector<TimeValue>& times,
               BakeProgress& progress,int percent) {
    auto* converted=static_cast<TriObject*>(evaluated.ConvertToType(snapshotTime,triObjectClassID));
    if (!converted) throw BakeError{L"A selected object could not be converted to a mesh snapshot."};
    Owned<TriObject> temporary(converted==&evaluated ? nullptr : converted);
    Owned<TriObject> snapshot(CreateNewTriObject());
    if (!snapshot) throw BakeError{L"Max could not create the baked mesh."};
    snapshot->GetMesh()=converted->GetMesh();
    const auto base=node.GetNodeTM(snapshotTime);
    AffineParts pivot{};
    decomp_affine(node.GetObjTMAfterWSM(snapshotTime)*Inverse(base),&pivot);
    Source source{std::move(snapshot),std::wstring(node.GetName())+L"_baked",node.GetMtl(),
        node.GetWireColor(),node.CastShadows(),node.RcvShadows(),pivot,{}};
    source.world.reserve(times.size());
    for (const auto time:times) {
        if (source.world.size()%1024==0) progress.update(percent);
        source.world.push_back(node.GetNodeTM(time));
    }
    return source;
}

template <class Key,class Value>
void writeKey(IKeyControl& keys,int i,TimeValue time,const Value& value) {
    Key key{};
    key.time=time;
    key.flags=0;
    key.val=value;
    if constexpr (requires { key.intan; }) {
        key.intan=key.outtan=Point3(0,0,0);
        key.inLength=key.outLength=Point3(1.f/3,1.f/3,1.f/3);
    }
    keys.SetKey(i,&key);
}

Owned<Control> controller(Interface& host,SClass_ID super,DWORD id) {
    Owned<Control> result(static_cast<Control*>(host.CreateInstance(super,Class_ID(id,0))));
    if (!result) throw BakeError{L"Max could not create a native animation controller."};
    return result;
}

void installKeys(Interface& host,INode& copy,INode& parent,const Source& source,
                 const std::vector<TimeValue>& times,bool linear,BakeProgress& progress,int percent) {
    auto prs=controller(host,CTRL_MATRIX3_CLASS_ID,PRS_CONTROL_CLASS_ID);
    auto position=controller(host,CTRL_POSITION_CLASS_ID,linear ? LININTERP_POSITION_CLASS_ID : HYBRIDINTERP_POSITION_CLASS_ID);
    auto rotation=controller(host,CTRL_ROTATION_CLASS_ID,linear ? LININTERP_ROTATION_CLASS_ID : HYBRIDINTERP_ROTATION_CLASS_ID);
    auto scale=controller(host,CTRL_SCALE_CLASS_ID,linear ? LININTERP_SCALE_CLASS_ID : HYBRIDINTERP_SCALE_CLASS_ID);
    if (!prs->SetPositionController(position.get())) throw BakeError{L"Max could not assign the position track."};
    position.release();
    if (!prs->SetRotationController(rotation.get())) throw BakeError{L"Max could not assign the rotation track."};
    rotation.release();
    if (!prs->SetScaleController(scale.get())) throw BakeError{L"Max could not assign the scale track."};
    scale.release();
    if (!copy.SetTMController(prs.get())) throw BakeError{L"Max could not assign the baked transform."};
    auto* installed=prs.release();
    auto* p=GetKeyControlInterface(installed->GetPositionController());
    auto* r=GetKeyControlInterface(installed->GetRotationController());
    auto* s=GetKeyControlInterface(installed->GetScaleController());
    if (!p || !r || !s) throw BakeError{L"The native tracks did not expose editable keys."};
    const int count=int(times.size());
    for (auto* keys:{p,r,s}) keys->SetNumKeys(count);
    const auto inverseGroup=Inverse(parent.GetNodeTM(times.front()));
    for (int i=0;i<count;++i) {
        if (i%1024==0) progress.update(percent);
        AffineParts affine{};
        decomp_affine(source.world[i]*inverseGroup,&affine);
        const ScaleValue stretch(affine.k*affine.f,affine.u);
        if (linear) {
            writeKey<ILinPoint3Key>(*p,i,times[i],affine.t);
            writeKey<ILinRotKey>(*r,i,times[i],affine.q);
            writeKey<ILinScaleKey>(*s,i,times[i],stretch);
        } else {
            writeKey<IBezPoint3Key>(*p,i,times[i],affine.t);
            writeKey<IBezQuatKey>(*r,i,times[i],affine.q);
            writeKey<IBezScaleKey>(*s,i,times[i],stretch);
        }
    }
    for (auto* keys:{p,r,s}) keys->SortKeys();
    installed->NotifyDependents(FOREVER,PART_ALL,REFMSG_CHANGE);
}

void rolloutRange(HWND window) {
    const auto custom=IsDlgButtonChecked(window,CT_BAKE_CUSTOM)==BST_CHECKED;
    for (int id:{CT_BAKE_FIRST,CT_BAKE_FIRST_SPIN,CT_BAKE_LAST,CT_BAKE_LAST_SPIN})
        EnableWindow(GetDlgItem(window,id),custom);
}

void spinner(HWND window,int id,int edit,int min,int max,int value) {
    if (auto* spin=SetupIntSpinner(window,id,edit,min,max,value)) ReleaseISpinner(spin);
}

int spinValue(HWND window,int id) {
    auto* spin=GetISpinner(GetDlgItem(window,id));
    if (!spin) return 0;
    const auto value=spin->GetIVal();
    ReleaseISpinner(spin);
    return value;
}

INT_PTR CALLBACK bakeDialog(HWND window,UINT message,WPARAM wp,LPARAM) {
    if (message==WM_INITDIALOG) {
        const auto active=GetCOREInterface()->GetAnimRange();
        const int frame=GetTicksPerFrame();
        const int limit=std::numeric_limits<TimeValue>::max()/frame;
        spinner(window,CT_BAKE_FIRST_SPIN,CT_BAKE_FIRST,-limit,limit,active.Start()/frame);
        spinner(window,CT_BAKE_LAST_SPIN,CT_BAKE_LAST,-limit,limit,active.End()/frame);
        spinner(window,CT_BAKE_STEP_SPIN,CT_BAKE_STEP,1,100000,1);
        CheckRadioButton(window,CT_BAKE_ACTIVE,CT_BAKE_CUSTOM,CT_BAKE_ACTIVE);
        SetDlgItemText(window,CT_BAKE_GROUP,L"Anim");
        SendDlgItemMessage(window,CT_BAKE_GROUP,EM_SETLIMITTEXT,127,0);
        rolloutRange(window);
        return TRUE;
    }
    if (message!=WM_COMMAND) return FALSE;
    switch (LOWORD(wp)) {
    case CT_BAKE_ACTIVE:
    case CT_BAKE_CUSTOM:
        rolloutRange(window);
        return TRUE;
    case CT_BAKE_RUN: {
        wchar_t group[128]{};
        GetDlgItemText(window,CT_BAKE_GROUP,group,128);
        const auto result=BakeSelection(IsDlgButtonChecked(window,CT_BAKE_ACTIVE)==BST_CHECKED,
            spinValue(window,CT_BAKE_FIRST_SPIN),spinValue(window,CT_BAKE_LAST_SPIN),spinValue(window,CT_BAKE_STEP_SPIN),
            IsDlgButtonChecked(window,CT_BAKE_LINEAR)==BST_CHECKED,group);
        SetDlgItemText(window,CT_BAKE_STATUS,Status());
        if (!result) GetCOREInterface()->DisplayTempPrompt(Status(),8000);
        return TRUE;
    }
    default: return FALSE;
    }
}
}

HWND AddBakeRollout(Interface* host,HINSTANCE module) {
    return host->AddRollupPage(module,MAKEINTRESOURCE(CT_BAKE_ROLLOUT),bakeDialog,L"Bake animation");
}

int BakeSelection(bool activeRange,int firstFrame,int lastFrame,int stepFrames,bool linear,
                  const wchar_t* groupName,bool showProgress) {
    try {
        auto& host=*GetCOREInterface();
        const auto times=bakeTimes(host,activeRange,firstFrame,lastFrame,stepFrames);
        const int selected=host.GetSelNodeCount();
        if (!selected) throw BakeError{L"Select the body and wheels or other geometry to bake."};
        if (std::size_t(selected)>5'000'000/times.size())
            throw BakeError{L"Too many transform keys. Select fewer objects or increase the frame step."};
        BakeProgress progress(host,showProgress);
        const auto snapshotTime=host.GetTime();
        std::vector<Source> sources;
        for (int i=0;i<selected;++i) {
            const auto percent=45*i/selected;
            progress.update(percent);
            auto* node=host.GetSelNode(i);
            auto* object=node ? node->EvalWorldState(snapshotTime).obj : nullptr;
            if (!object || object->SuperClassID()!=GEOMOBJECT_CLASS_ID) continue;
            if (!object->CanConvertToType(triObjectClassID))
                throw BakeError{L"A selected geometry object cannot be made into a mesh snapshot."};
            sources.push_back(capture(*node,*object,snapshotTime,times,progress,percent));
        }
        if (sources.empty()) throw BakeError{L"Select at least one renderable geometry object."};

        BakeEdit edit;
        INodeTab copies;
        for (auto& source:sources) {
            progress.update(45+20*copies.Count()/int(sources.size()));
            MSTR name(source.name.c_str());
            host.MakeNameUnique(name);
            auto* node=host.CreateObjectNode(source.mesh.get());
            if (!node) throw BakeError{L"Max could not create a baked object."};
            source.mesh.release();
            node->SetName(name);
            node->SetMtl(source.material);
            node->SetWireColor(source.color);
            node->SetRenderable(TRUE);
            node->SetCastShadows(source.castShadows);
            node->SetRcvShadows(source.receiveShadows);
            node->SetObjOffsetPos(source.offset.t);
            node->SetObjOffsetRot(source.offset.q);
            node->SetObjOffsetScale(ScaleValue(source.offset.k*source.offset.f,source.offset.u));
            copies.Append(1,&node);
        }
        std::wstring chosen=groupName ? groupName : L"";
        const auto first=chosen.find_first_not_of(L" \t\r\n");
        if (first==std::wstring::npos) chosen=L"Anim";
        else chosen=chosen.substr(first,chosen.find_last_not_of(L" \t\r\n")-first+1);
        MSTR name(chosen.c_str());
        host.MakeNameUnique(name);
        host.ClearNodeSelection(FALSE);
        auto* group=host.GroupNodes(&copies,&name,TRUE);
        if (!group) throw BakeError{L"Max could not group the baked objects."};
        for (int i=0;i<copies.Count();++i) {
            const auto percent=65+35*i/copies.Count();
            progress.update(percent);
            installKeys(host,*copies[i],*group,sources[i],times,linear,progress,percent);
        }
        progress.update(100);
        edit.commit();
        host.RedrawViews(host.GetTime());
        SetStatus(L"Baked "+std::to_wstring(copies.Count())+L" objects with "+std::to_wstring(times.size())+L" keys per track.");
        return copies.Count();
    } catch (const BakeError& error) {
        SetStatus(error.text);
    } catch (const std::bad_alloc&) {
        SetStatus(L"Insufficient memory for this bake. Shorten the range or select fewer objects.");
    } catch (...) {
        SetStatus(L"Max could not complete the animation bake.");
    }
    return 0;
}
}
