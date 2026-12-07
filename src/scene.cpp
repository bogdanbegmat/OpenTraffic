#include "classes.h"
#include "driving.hpp"
#include "vehicle_dynamics.h"
#include "vendor_motion.h"
#include "fleet_controls.hpp"
#include "surface_face.hpp"
#include "scene.h"
#include <triobj.h>
#include <polyshp.h>
#include <modstack.h>
#include <units.h>
#include <hold.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace ct {
namespace {
constexpr wchar_t surfaceFlag[] = L"CityTraffic2027_Surface";
std::wstring statusText;
struct Problem { std::wstring text; };
[[noreturn]] void fail(const std::wstring& text) { throw Problem{text}; }
Interface* host() { return GetCOREInterface(); }
template<class Action>
int action(Action perform) {
    try { return perform(); }
    catch (const Problem& e) { SetStatus(e.text); }
    catch (const std::bad_alloc&) { SetStatus(L"Insufficient memory for this trace. Shorten the range or reduce the samples."); }
    catch (const std::exception& e) {
        const std::string msg=e.what();
        SetStatus(std::wstring(msg.begin(),msg.end()));
    }
    return 0;
}
struct Edit {
    bool active=true;
    Edit() { theHold.Begin(); }
    ~Edit() { if (active) theHold.Cancel(); }
    void commit(const wchar_t* name) { theHold.Accept(name); active=false; }
};
void descendants(INode* parent, std::vector<INode*>& out) {
    for (int i=0;i<parent->NumberOfChildren();++i) {
        INode* node=parent->GetChildNode(i);
        out.push_back(node);
        descendants(node,out);
    }
}
std::vector<INode*> nodes() {
    std::vector<INode*> result;
    descendants(host()->GetRootNode(),result);
    return result;
}
Object* base(INode* n) { Object* obj=n->GetObjectRef(); return obj ? obj->FindBaseObject() : nullptr; }
double unit() { return GetSystemUnitScale(UNITS_METERS); }
CtPoint metres(Point3 p) { double s=unit(); return {p.x*s,p.y*s,p.z*s}; }
CtPoint vector(Point3 p) { return {p.x,p.y,p.z}; }
Point3 native(CtPoint p) { return Point3(float(p.x),float(p.y),float(p.z)); }
Point3 axis(const Matrix3& m,int k) {
    auto v=m.GetRow(k);
    if (Length(v)<1e-8f) fail(L"A traffic object has a zero-scale axis.");
    return Normalize(v);
}
void repaint() { host()->RedrawViews(host()->GetTime()); }
void uniqueName(INode* n,const wchar_t* initial) { MSTR name(initial); host()->MakeNameUnique(name); n->SetName(name); }
bool isSurface(INode* n) { BOOL value=FALSE; return n->GetUserPropBool(surfaceFlag,value) && value; }
struct SurfaceUndo final:RestoreObj {
    ULONG handle;
    bool before,after;
    SurfaceUndo(INode* n,bool a,bool b):handle(n->GetHandle()),before(a),after(b) {}
    void set(bool enabled) { if (auto* n=host()->GetINodeByHandle(handle)) n->SetUserPropBool(surfaceFlag,enabled); }
    void Restore(int) override { set(before); }
    void Redo() override { set(after); }
};
struct Part { INode* node; PartInfo info; };
struct Rig { INode* node; IParamBlock2* block; std::vector<Part> parts; };
std::vector<Rig> rigs(const std::vector<INode*>& all,int* unbound=nullptr) {
    std::vector<Rig> result;
    std::unordered_map<INode*,size_t> owners;
    for (auto* n:all) {
        Object* obj=base(n);
        if (KindOf(obj)==Kind::Vehicle) {
            owners.emplace(n,result.size());
            result.push_back({n,Params(obj),{}});
        }
    }
    for (auto* n:all) if (KindOf(n->GetTMController())==Kind::Part) {
        PartInfo p;
        if (!ReadPart(n,p) || !owners.contains(p.rig)) {
            if (unbound) ++*unbound;
            continue;
        }
        result[owners[p.rig]].parts.push_back({n,p});
    }
    return result;
}
bool completeRig(const Rig& r, TimeValue t) {
    int axles = r.block->GetInt(vehicle::AxleCount,t);
    std::set<int> indices;
    for (const auto& p:r.parts) indices.insert(p.info.index);
    return (axles==2 || axles==3) && r.parts.size()==size_t(1+axles*2) &&
        indices.size()==r.parts.size() && *indices.begin()==0 && *indices.rbegin()==axles*2;
}
bool hasNativeBinding(const Rig& r) {
    return std::any_of(r.parts.begin(),r.parts.end(),[](const Part& part){return part.info.nativeOffsets;});
}
bool canTracePartialLegacyRig(const Rig& r, TimeValue t) {
    // Axle measurements survive removal of every mesh, including on an untraced copy.
    // A newly placed, unconfigured helper has no wheel radius or wheelbase.
    const int axles=r.block->GetInt(vehicle::AxleCount,t);
    if ((axles!=2 && axles!=3) || r.block->Count(vehicle::WheelPosition)<axles ||
        r.block->Count(vehicle::WheelSize)<axles) return false;
    unsigned occupied=0;
    for (const auto& member:r.parts) {
        const int slot=member.info.index;
        if (slot<0 || slot>2*axles || (occupied & (1u<<slot))) return false;
        occupied|=1u<<slot;
    }
    for (auto param:{vehicle::Length,vehicle::Width,vehicle::Height}) {
        const double metres=r.block->GetFloat(param,t)*unit();
        if (!std::isfinite(metres) || metres<=(param==vehicle::Height?.01:.02)) return false;
    }
    const int type=r.block->GetInt(vehicle::Type,t);
    if (type<0 || type>2) return false;
    for (auto param:{vehicle::Acceleration,vehicle::Maneuverability,vehicle::Speed,vehicle::Rigidity,vehicle::StopTime})
        if (!std::isfinite(r.block->GetFloat(param,t))) return false;
    double axleY[3]{};
    for (int a=0;a<axles;++a) {
        const auto center=metres(r.block->GetPoint3(vehicle::WheelPosition,t,a));
        const auto size=metres(r.block->GetPoint3(vehicle::WheelSize,t,a));
        if (!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
            !std::isfinite(size.x) || !std::isfinite(size.y) || !std::isfinite(size.z) ||
            std::abs(size.y)<=.005) return false;
        axleY[a]=center.y;
    }
    return ct_axle_wheelbase(axleY,axles)>.05;
}
Box3 worldBox(INode* n,TimeValue t) {
    auto state=n->EvalWorldState(t);
    if (!state.obj || state.obj->SuperClassID()!=GEOMOBJECT_CLASS_ID)
        fail(std::wstring(L"Select body and wheel geometry: ")+n->GetName());
    Box3 box;
    auto tm=n->GetObjectTM(t);
    state.obj->GetDeformBBox(t,box,&tm);
    if (box.IsEmpty()) fail(std::wstring(L"Empty vehicle geometry: ")+n->GetName());
    return box;
}
}
const wchar_t* Status() { return statusText.c_str(); }
void SetStatus(std::wstring text) { statusText=std::move(text); }
INode* CurrentSurface() {
    for (auto* n:nodes()) if (isSurface(n)) return n;
    return nullptr;
}
int PickSurface(INode* surface) {
    return action([&]{
        if (!surface) fail(L"Pick a road surface mesh.");
        auto obj=surface->EvalWorldState(host()->GetTime()).obj;
        if (!obj || !obj->CanConvertToType(Class_ID(TRIOBJ_CLASS_ID,0)))
            fail(L"Choose geometry that can be evaluated as a triangle mesh.");
        Edit change;
        for (auto* n:nodes()) if (isSurface(n)!=(n==surface)) {
            theHold.Put(new SurfaceUndo(n,isSurface(n),n==surface));
            n->SetUserPropBool(surfaceFlag,n==surface);
        }
        change.commit(L"OpenTraffic road surface");
        SetStatus(std::wstring(L"Surface: ")+surface->GetName());
        return 1;
    });
}
int SetUpVehicle(int type) {
    return action([&]{
        if (type<0||type>2) fail(L"Choose Car, Bus or Truck.");
        TimeValue t=host()->GetTime();
        std::vector<INode*> selected;
        for (int i=0;i<host()->GetSelNodeCount();++i) {
            INode* n=host()->GetSelNode(i);
            if (n->IsGroupHead()) {
                std::vector<INode*> children;
                descendants(n,children);
                for (auto* c:children) if (base(c) && base(c)->SuperClassID()==GEOMOBJECT_CLASS_ID) selected.push_back(c);
            } else selected.push_back(n);
        }
        std::sort(selected.begin(),selected.end(),[](auto* a,auto* b){return a->GetHandle()<b->GetHandle();});
        selected.erase(std::unique(selected.begin(),selected.end()),selected.end());
        if (selected.size()!=5 && selected.size()!=7) fail(L"Select one body and four or six separate wheels facing world +Y.");
        std::unordered_map<INode*,Box3> boxes;
        Box3 whole; whole.Init();
        for (auto* n:selected) {
            if (KindOf(n->GetTMController())==Kind::Part) fail(L"The selection already contains a bound OpenTraffic part.");
            auto b=worldBox(n,t);
            boxes.emplace(n,b); whole+=b;
        }
        auto footprint=[&](INode* n){Point3 w=boxes.at(n).Width(); return w.x*w.y;};
        auto body=std::max_element(selected.begin(),selected.end(),[&](auto* a,auto* b){return footprint(a)<footprint(b);});
        std::iter_swap(body,selected.begin());
        std::sort(selected.begin()+1,selected.end(),[&](auto* a,auto* b){return boxes.at(a).Center().y>boxes.at(b).Center().y;});
        const int axles=int(selected.size()/2);
        const Point3 dim=whole.Width();
        const float clearance=dim.x*.1f;
        Point3 center=boxes.at(selected.front()).Center();
        center.z=whole.Min().z;
        std::array<Point3,3> wheelPos{},wheelSize{};
        for (auto& p:wheelPos) p=Point3(0,0,0);
        for (auto& p:wheelSize) p=Point3(0,0,0);
        for (int a=0;a<axles;++a) {
            auto& left=selected[a*2+1]; auto& right=selected[a*2+2];
            if (boxes.at(left).Center().x>boxes.at(right).Center().x) std::swap(left,right);
            auto l=boxes.at(left).Center()-center,r=boxes.at(right).Center()-center;
            if (l.x>=0||r.x<=0 || std::abs(l.y-r.y)>.35f*dim.y) fail(L"Wheel geometry must form left/right axles with the vehicle facing +Y.");
            wheelPos[a]=Point3((r.x-l.x)*.5f,(l.y+r.y)*.5f,(l.z+r.z)*.5f);
            wheelSize[a]=(boxes.at(left).Width()+boxes.at(right).Width())*.25f;
            if (wheelSize[a].z*unit()<.005) fail(L"Check the wheel geometry, pivot placement and system units.");
        }
        Edit change;
        auto* obj=static_cast<Object*>(Create(Kind::Vehicle));
        if (!obj) fail(L"Could not create the OpenTraffic vehicle helper.");
        auto* owner=host()->CreateObjectNode(obj);
        if (!owner) {obj->DeleteThis(); fail(L"Max could not create the vehicle node.");}
        if (!SetRigNodeSetup(owner,true)) fail(L"Could not store the vehicle's wheel offset convention.");
        uniqueName(owner,L"Vehicle001");
        Matrix3 anchor=TransMatrix(center);
        owner->SetNodeTM(t,anchor);
        auto* p=Params(obj);
        p->SetValue(vehicle::Length,t,dim.y+clearance); p->SetValue(vehicle::Width,t,dim.x+clearance);
        p->SetValue(vehicle::Height,t,dim.z+.5f*clearance);
        p->SetValue(vehicle::Type,t,type); p->SetValue(vehicle::AxleCount,t,axles);
        p->SetValue(vehicle::Speed,t,type==0?200.f:100.f);
        p->SetValue(vehicle::StopTime,t,type==0?60.f:10.f);
        p->SetCount(vehicle::WheelPosition,3); p->SetCount(vehicle::WheelSize,3);
        for (int i=0;i<3;++i) {
            p->SetValue(vehicle::WheelPosition,t,wheelPos[i],i); p->SetValue(vehicle::WheelSize,t,wheelSize[i],i);
        }
        for (int i=0;i<int(selected.size());++i) {
            INode* n=selected[i];
            Matrix3 rest=n->GetNodeTM(t)*Inverse(anchor);
            if (i>0) {
                // Each axle is centered on the body. Preserve each wheel's pivot offset from its geometry.
                Point3 axle=wheelPos[(i-1)/2];
                if (i%2) axle.x=-axle.x;
                rest.SetTrans(n->GetNodeTM(t).GetTrans()-boxes.at(n).Center()+axle);
            }
            auto* ctrl=NewPartController(owner,i,rest);
            if (!ctrl || !selected[i]->SetTMController(ctrl)) fail(L"Max refused a vehicle part controller.");
            selected[i]->InvalidateTreeTM();
        }
        host()->SelectNode(owner);
        change.commit(L"OpenTraffic vehicle setup");
        repaint();
        SetStatus(std::wstring(L"Set up ")+owner->GetName()+L" with "+std::to_wstring(axles*2)+L" wheels.");
        return 1;
    });
}
int CopyVehicles(int count,int direction,double spacing) {
    return action([&]{
        if (count<1 || count>1000 || direction<0 || direction>3 || !std::isfinite(spacing) || spacing<0)
            fail(L"Choose a copy count from 1 to 1000 and a direction.");
        auto all=rigs(nodes());
        std::set<INode*> selected;
        for (int i=0;i<host()->GetSelNodeCount();++i) selected.insert(host()->GetSelNode(i));
        INodeTab result;
        Edit change;
        for (auto& r:all) if (selected.contains(r.node)) {
            if (!completeRig(r,host()->GetTime())) fail(std::wstring(L"Vehicle needs a full set of wheels and a body to copy: ")+r.node->GetName());
            INodeTab original;
            original.Append(1,&r.node);
            for (auto& p:r.parts) original.Append(1,&p.node);
            Point3 step=direction==0?Point3(-1,0,0):direction==1?Point3(1,0,0):direction==2?Point3(0,1,0):Point3(0,-1,0);
            float automatic=r.block->GetFloat(direction<2?vehicle::Width:vehicle::Length,host()->GetTime())+float(1.0/unit());
            step*=spacing>0?float(spacing/unit()):automatic;
            for (int k=1;k<=count;++k) {
                INodeTab from,to;
                Point3 offset=step*float(k);
                if (!GetCOREInterface8()->CloneNodes(original,offset,false,NODE_COPY,&from,&to) || from.Count()!=to.Count())
                    fail(L"Max could not clone the full rig.");
                INode* copy=nullptr;
                for (int i=0;i<from.Count();++i) if (from[i]==r.node) copy=to[i];
                if (!copy) fail(L"The cloned rig is missing.");
                if (base(copy)==base(r.node) || !ClearRigMotion(copy)
                    || !SetRigNodeSetup(copy,hasNativeBinding(r) || RigUsesNativeOffsets(r.node)))
                    fail(L"Could not store the copied vehicle's wheel offset convention.");
                for (int i=0;i<from.Count();++i) if (KindOf(from[i]->GetTMController())==Kind::Part) {
                    PartInfo info;
                    if (!ReadPart(from[i],info)) fail(L"A source part has no rest pose.");
                    // Copy the stored offset in its source convention. Imported wheels
                    // store their offset from the axle and native wheels from the rig.
                    const auto offset=Params(from[i]->GetTMController())->GetMatrix3(part::Offset,host()->GetTime());
                    if (!to[i]->SetTMController(NewPartController(copy,info.index,offset,info.nativeOffsets)))
                        fail(L"Could not bind the cloned wheel or body.");
                    to[i]->InvalidateTreeTM();
                }
                result.Append(1,&copy);
            }
        }
        if (!result.Count()) fail(L"Select an OpenTraffic vehicle helper to copy.");
        host()->ClearNodeSelection(FALSE); host()->SelectNodeTab(result,TRUE,FALSE);
        change.commit(L"Copy OpenTraffic vehicles");
        repaint(); SetStatus(L"Created "+std::to_wstring(result.Count())+L" vehicle copies.");
        return result.Count();
    });
}

namespace {
struct SignalNode {
    INode* node;
    IParamBlock2* block;
    float halfWidth,halfLength;
};
struct FleetControlNode {
    SignalNode source;
    FleetControlKind kind;
};

struct Snapshot {
    std::vector<CtPoint> points;
    std::vector<CtRoad> roads;
    std::vector<CtCross> crosses;
    std::vector<CtControl> controls;
    std::vector<SignalNode> trafficLights;
    std::vector<CtVehicle> drivers;
    std::vector<double> times,signals;
    std::vector<Rig> vehicles;
    std::vector<DriveRoad> driveRoads;
    std::vector<std::vector<ct_reference_road::Vec3>> crossPolylines;
    std::vector<ct_reference_road::SpecialStrip> specialStrips;
    std::vector<FleetControlNode> fleetControls;
    std::vector<ct_reference_road::SpawnObstacle> spawnObstacles;
    bool canStoreRigCurves=false;
    bool hasLegacyRig=false;
    int incomplete=0,unbound=0;
};
int finishTrace(const Snapshot& s,int frames) {
    const auto count=s.vehicles.size();
    std::wstring summary=std::to_wstring(count)+(count==1 ? L" vehicle, " : L" vehicles, ")+std::to_wstring(frames)+L" frames.";
    if (s.incomplete || s.unbound) summary+=L" Skipped "+std::to_wstring(s.incomplete)+L" incomplete rigs and "+std::to_wstring(s.unbound)+L" unbound parts.";
    SetStatus(std::move(summary));
    return int(count);
}
std::vector<ct_reference_road::Vec3> worldPolyline(const PolyLine& line,const Matrix3& tm) {
    if (line.numPts>1'000'000) fail(L"The spline exceeds the supported point count.");
    std::vector<ct_reference_road::Vec3> points;
    points.reserve(line.numPts);
    for (int j=0;j<line.numPts;++j) {
        const auto q=line.pts[j].p*tm;
        points.push_back({q.x,q.y,q.z});
    }
    return points;
}
void splineInputs(Snapshot& s,INode* n,TimeValue t) {
    std::vector<std::pair<Kind,IParamBlock2*>> layers;
    Object* obj=n->GetObjOrWSMRef();
    while (obj && (obj->SuperClassID()==GEN_DERIVOB_CLASS_ID || obj->SuperClassID()==WSM_DERIVOB_CLASS_ID || obj->SuperClassID()==DERIVOB_CLASS_ID)) {
        auto* stack=static_cast<IDerivedObject*>(obj);
        for (int i=0;i<stack->NumModifiers();++i) {
            Modifier* mod=stack->GetModifier(i);
            Kind kind=KindOf(mod);
            if (mod->IsEnabled() && (kind==Kind::Road || kind==Kind::Cross)) layers.emplace_back(kind,Params(mod));
        }
        obj=stack->GetObjRef();
    }
    if (layers.empty()) return;
    auto state=n->EvalWorldState(t);
    if (!state.obj || !state.obj->IsShapeObject()) fail(std::wstring(L"OpenTraffic roads and crossings require a spline: ")+n->GetName());
    auto* shape=static_cast<ShapeObject*>(state.obj);
    Matrix3 tm=n->GetObjTMAfterWSM(t);
    PolyShape poly;
    if (s.canStoreRigCurves)
        shape->MakePolyShape(t,poly,PSHAPE_BUILTIN_STEPS,FALSE);
    float scale=std::max({Length(tm.GetRow(0)),Length(tm.GetRow(1)),Length(tm.GetRow(2))});
    for (int curve=0;curve<shape->NumberOfCurves(t);++curve) {
        double length=shape->LengthOfCurve(t,curve)*scale*unit();
        if (length<.001) continue;
        if (!std::isfinite(length) || length>200000) fail(L"Check road length and system units before tracing.");
        int steps=std::max(2,int(std::ceil(length/2.0)));
        unsigned first=unsigned(s.points.size());
        for (int i=0;i<=steps;++i) {
            auto pt=metres(shape->InterpCurve3D(t,curve,float(i)/steps,PARAM_NORMALIZED)*tm);
            if (i==0 || std::hypot(std::hypot(pt.x-s.points.back().x,pt.y-s.points.back().y),pt.z-s.points.back().z)>.0001)
                s.points.push_back(pt);
        }
        unsigned count=unsigned(s.points.size())-first;
        if (count<2) continue;
        bool closed=shape->CurveClosed(t,curve)!=0;
        for (auto [kind,p]:layers) {
            if (kind==Kind::Road) {
                unsigned classes=0;
                for (int i=0;i<3;++i) if(p->GetInt(road::EnabledClasses,t,i)) classes|=1u<<i;
                s.roads.push_back({first,count,unsigned(p->GetInt(road::Forward,t)),unsigned(p->GetInt(road::Backward,t)),classes,
                    (closed?CT_ROAD_CLOSED:0u)|(p->GetInt(road::Reverse,t)?CT_ROAD_REVERSE:0u),
                    p->GetFloat(road::LaneWidth,t)*unit(),p->GetFloat(road::Shift,t)*unit(),p->GetFloat(road::Speed,t)/3.6});
                if (curve<poly.numLines && poly.lines[curve].numPts>=2) {
                    s.driveRoads.push_back({worldPolyline(poly.lines[curve],tm),s.roads.back()});
                }
            } else {
                s.crosses.push_back({first,count,(closed?CT_CROSS_CLOSED:0u)|(p->GetInt(cross::Left,t)?CT_TURN_LEFT:0u)|
                    (p->GetInt(cross::Right,t)?CT_TURN_RIGHT:0u),p->GetFloat(cross::Speed,t)/3.6});
                if (curve<poly.numLines && poly.lines[curve].numPts>=2)
                    s.crossPolylines.push_back(worldPolyline(poly.lines[curve],tm));
            }
        }
    }
}
Snapshot capture(int first,int last,int samples) {
    Snapshot s;
    TimeValue frame=GetTicksPerFrame();
    if (last<=first || (samples!=1 && samples!=2 && samples!=4) || frame%samples)
        fail(L"Choose an increasing frame range and a sampling rate supported by the scene frame rate.");
    int64_t lo=int64_t(first)*frame,hi=int64_t(last)*frame;
    if (lo<=std::numeric_limits<TimeValue>::min() || hi>=std::numeric_limits<TimeValue>::max())
        fail(L"The selected frame range exceeds Max time bounds.");
    int step=frame/samples;
    auto all=nodes();
    const auto t=TimeValue(lo);
    s.vehicles=rigs(all,&s.unbound);
    s.incomplete=int(std::erase_if(s.vehicles,[&](const Rig& r){
        return !completeRig(r,t) && (hasNativeBinding(r) || !canTracePartialLegacyRig(r,t));
    }));
    s.hasLegacyRig=std::any_of(s.vehicles.begin(),s.vehicles.end(),[](const Rig& r){
        return !r.parts.empty() && !hasNativeBinding(r);
    });
    if (!s.hasLegacyRig)
        s.incomplete+=int(std::erase_if(s.vehicles,[](const Rig& r){return r.parts.empty();}));
    if (std::none_of(s.vehicles.begin(),s.vehicles.end(),[](const Rig& r){return !r.parts.empty();}))
        fail(L"Set up at least one vehicle with bound geometry before tracing.");
    // The animation belongs to the vehicle object. Instances with different
    // node transforms must keep separate part tracks.
    std::unordered_set<Object*> objects,instanced;
    for (auto* n:all) {
        auto* obj=base(n);
        if (KindOf(obj)==Kind::Vehicle && !objects.insert(obj).second) instanced.insert(obj);
    }
    s.canStoreRigCurves=std::none_of(s.vehicles.begin(),s.vehicles.end(),[&](const Rig& r){
        return instanced.contains(base(r.node));
    });
    // A native vehicle added to an imported fleet joins that fleet's road placement.
    // A fleet authored entirely in this plug-in retains its authored starting deck.
    if (s.vehicles.size()>1 && !s.hasLegacyRig) s.canStoreRigCurves=false;
    const uint64_t count=uint64_t((hi-lo)/step)+1;
    if (!MotionRangeFits(t,step,size_t(count)) || !ct_trace_size_fits(s.vehicles.size(),count,double(hi-lo)/TIME_TICKSPERSEC))
        fail(L"This vehicle count and frame range are too large for one trace. Reduce the frame range or sampling rate.");
    size_t parts=0,signals=0;
    for (auto& r:s.vehicles) parts+=r.parts.size();
    for (auto* n:all) {
        Object* obj=base(n);
        if (KindOf(obj)==Kind::TrafficLight && Params(obj)->GetInt(helper::SignalMode,t)) ++signals;
    }
    if (signals && count>std::numeric_limits<uint32_t>::max()/signals) fail(L"Too many animated signal samples for one trace.");
    const uint64_t bytes=count*(sizeof(double)*(1+signals)+s.vehicles.size()*sizeof(CtPose)+parts*sizeof(Matrix3));
    MEMORYSTATUSEX memory{sizeof(MEMORYSTATUSEX)};
    if (GlobalMemoryStatusEx(&memory) && bytes>std::min(memory.ullAvailPhys,memory.ullAvailPageFile))
        fail(L"The body, wheel and signal samples for this trace exceed available memory.");
    s.times.reserve(size_t(count)); s.signals.reserve(size_t(count)*signals);
    for (int64_t tick=lo;tick<=hi;tick+=step) s.times.push_back(double(tick)/TIME_TICKSPERSEC);
    for (auto& r:s.vehicles) {
        auto* p=r.block; auto tm=r.node->GetNodeTM(t);
        int type=p->GetInt(vehicle::Type,t);
        if (type<0||type>2) fail(L"Unknown vehicle type.");
        s.drivers.push_back({metres(tm.GetTrans()),vector(axis(tm,1)),p->GetFloat(vehicle::Length,t)*unit(),
            p->GetFloat(vehicle::Width,t)*unit(),p->GetFloat(vehicle::Height,t)*unit(),p->GetFloat(vehicle::Acceleration,t),
            p->GetFloat(vehicle::Maneuverability,t)/3.6,p->GetFloat(vehicle::Speed,t)/3.6,p->GetFloat(vehicle::StopTime,t),1u<<type});
        auto& driver=s.drivers.back();
        const auto axles=p->GetInt(vehicle::AxleCount,t);
        if (p->Count(vehicle::WheelPosition)>=axles) {
            double axleY[3]{};
            const auto scale=unit();
            for (int a=0;a<axles;++a) axleY[a]=p->GetPoint3(vehicle::WheelPosition,t,a).y*scale;
            driver.wheelbase=ct_axle_wheelbase(axleY,axles);
        }
        Matrix3 archived;
        const bool originalBody=std::any_of(r.parts.begin(),r.parts.end(),
            [](const Part& part){return part.info.index==0 && part.info.usesOriginalMotion;});
        if (originalBody && ArchivedPose(r.node,t,archived)) {
            driver.archivedPosition=metres(archived.GetTrans());
            driver.archivedForward=vector(axis(archived,1));
            driver.hasArchivedPose=1;
        }
    }
    // The original constructs its fleet road network from frame zero.
    const TimeValue guideTime=s.canStoreRigCurves && s.hasLegacyRig ? 0 : t;
    for (auto* n:all) {
        splineInputs(s,n,guideTime);
        Object* obj=base(n); Kind k=KindOf(obj);
        if (k<Kind::BusStop || k>Kind::TrafficLight) continue;
        auto* p=Params(obj); const auto tm=n->GetNodeTM(t);
        if (s.canStoreRigCurves && (s.vehicles.size()>1 || s.hasLegacyRig)) {
            const float hw=p->GetFloat(helper::Width,0),hl=p->GetFloat(helper::Length,0);
            if (k==Kind::Parking || k==Kind::BusStop) {
                const bool bus=k==Kind::BusStop;
                AppendFleetServiceStrips(s.specialStrips,{bus?FleetServiceKind::BusStop:FleetServiceKind::Parking,
                    n->GetObjTMAfterWSM(0),hw,hl,bus && p->GetInt(helper::Reverse,0)!=0,
                    bus?0.f:p->GetFloat(helper::AccessAngle,0),s.driveRoads.size()});
            } else if (k!=Kind::TrafficLight) {
                const auto kind=k==Kind::Obstacle ? FleetControlKind::Obstacle :
                    k==Kind::StopLine ? FleetControlKind::StopLine : FleetControlKind::SpeedLimiter;
                s.fleetControls.push_back({{n,p,hw,hl},kind});
                if (kind==FleetControlKind::Obstacle) {
                    const auto m=n->GetObjTMAfterWSM(t);
                    const auto vec=[](const Point3& v){return ct_reference_road::Vec3{v.x,v.y,v.z};};
                    s.spawnObstacles.push_back({{vec(m.GetTrans()),vec(m.GetRow(1)),vec(m.GetRow(0)),vec(m.GetRow(2))},hw,hl});
                }
            }
        }
        CtControl c{};
        c.kind=CT_BUS_STOP+unsigned(k)-unsigned(Kind::BusStop);
        Point3 center;
        float width=0,length=0;
        ControlFootprint(k,p->GetFloat(helper::Width,t),p->GetFloat(helper::Length,t),center,width,length);
        c.position=metres(center*tm); c.forward=vector(axis(tm,1));
        c.width=width*Length(tm.GetRow(0))*unit();
        c.length=length*Length(tm.GetRow(1))*unit();
        if (k==Kind::BusStop && p->GetInt(helper::Reverse,t)) c.flags|=CT_REVERSE_CONTROL;
        if (k==Kind::Parking) c.value=p->GetFloat(helper::AccessAngle,t)*std::numbers::pi/180.;
        if (k==Kind::SpeedLimiter) c.value=p->GetFloat(helper::Speed,t)/3.6;
        if (k==Kind::TrafficLight) {
            s.trafficLights.push_back({n,p,p->GetFloat(helper::Width,0),p->GetFloat(helper::Length,0)});
            c.period=double(p->GetInt(helper::SignalPeriod,t))/TIME_TICKSPERSEC;
            for (int i=0;i<24 && i<p->Count(helper::SignalDiagram);++i)
                if (p->GetInt(helper::SignalDiagram,t,i)) c.greenMask|=1u<<i;
            if (p->GetInt(helper::SignalMode,t)) {
                c.flags|=CT_ANIMATED_SIGNAL;
                c.firstSignalValue=unsigned(s.signals.size());
                for (int64_t tick=lo;tick<=hi;tick+=step) s.signals.push_back(p->GetFloat(helper::SignalInput,TimeValue(tick)));
            }
        }
        s.controls.push_back(c);
    }
    if (s.roads.empty()) fail(L"Apply OpenTraffic Road (WSM) to a spline before tracing.");
    return s;
}
CtPoint subtract(CtPoint a,CtPoint b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
CtPoint cross(CtPoint a,CtPoint b) {
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
double dot(CtPoint a,CtPoint b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
struct Triangle {
    CtPoint a,b,c;

    double intersect(CtPoint origin,CtPoint direction) const {
        const auto first=subtract(b,a),second=subtract(c,a);
        const auto p=cross(direction,second);
        const double determinant=dot(first,p);
        const double miss=std::numeric_limits<double>::quiet_NaN();
        if (std::abs(determinant)<=1.e-14) return miss;
        const auto delta=subtract(origin,a),q=cross(delta,first);
        const double u=dot(delta,p)/determinant,v=dot(direction,q)/determinant;
        if (u<-.00001 || v<-.00001 || u+v>1.00001) return miss;
        return dot(second,q)/determinant;
    }
};
class SurfaceGrid {
    std::vector<Triangle> triangles;
    std::vector<SurfaceFace> wheelFaces;
    std::vector<std::vector<unsigned>> cells;
    double unitsPerMetre=1./unit();
    double x0=0,y0=0,cell=1;
    int nx=0,ny=0;
    int x(double p) const {return std::clamp(int(std::floor((p-x0)/cell)),0,nx-1);}
    int y(double p) const {return std::clamp(int(std::floor((p-y0)/cell)),0,ny-1);}
public:
    explicit SurfaceGrid(INode* surface,TimeValue t,bool wheelContact=false) {
        if (!surface) return;
        auto* src=surface->EvalWorldState(t).obj;
        if (!src || !src->CanConvertToType(Class_ID(TRIOBJ_CLASS_ID,0))) fail(L"The selected surface no longer contains mesh geometry.");
        auto* tri=static_cast<TriObject*>(src->ConvertToType(t,Class_ID(TRIOBJ_CLASS_ID,0)));
        if (!tri) fail(L"Could not read the selected surface.");
        struct Temp {TriObject* obj; ~Temp(){if(obj)obj->DeleteThis();}} temp{tri==src?nullptr:tri};
        auto& m=tri->GetMesh();
        const auto tm=surface->GetObjTMAfterWSM(t);
        std::vector<CtPoint> verts;
        std::vector<Point3> sceneVerts;
        if (wheelContact) sceneVerts.reserve(m.getNumVerts());
        for (int i=0;i<m.getNumVerts();++i) {
            const auto v=m.getVert(i)*tm;
            verts.push_back(metres(v));
            if (wheelContact) sceneVerts.push_back(v);
        }
        if (verts.empty() || !m.getNumFaces()) fail(L"The selected surface is empty.");
        x0=verts[0].x; y0=verts[0].y; double xmax=x0,ymax=y0;
        for (auto p:verts){x0=std::min(x0,p.x);y0=std::min(y0,p.y);xmax=std::max(xmax,p.x);ymax=std::max(ymax,p.y);}
        cell=std::max({1.,(xmax-x0)/180.,(ymax-y0)/180.});
        nx=1+int((xmax-x0)/cell); ny=1+int((ymax-y0)/cell); cells.resize(size_t(nx)*ny);
        for (int i=0;i<m.getNumFaces();++i) {
            const Face& f=m.getFace(i);
            Triangle tr{verts.at(f.v[0]),verts.at(f.v[1]),verts.at(f.v[2])};
            const auto normal=cross(subtract(tr.b,tr.a),subtract(tr.c,tr.a));
            if (dot(normal,normal)<1.e-24) continue;
            unsigned index=unsigned(triangles.size());triangles.push_back(tr);
            if (wheelContact) wheelFaces.emplace_back(sceneVerts[f.v[0]],sceneVerts[f.v[1]],sceneVerts[f.v[2]]);
            const int a=x(std::min({tr.a.x,tr.b.x,tr.c.x})),b=x(std::max({tr.a.x,tr.b.x,tr.c.x}));
            const int c=y(std::min({tr.a.y,tr.b.y,tr.c.y})),d=y(std::max({tr.a.y,tr.b.y,tr.c.y}));
            for (int j=c;j<=d;++j) for (int k=a;k<=b;++k) cells[size_t(j)*nx+k].push_back(index);
        }
    }
    bool present() const { return nx>0; }
    bool height(double wx,double wy,double reference,double& result) const {
        if (!nx) return false;
        double best=std::numeric_limits<double>::infinity();
        for (auto idx:cells[size_t(y(wy))*nx+x(wx)]) {
            const auto& [a,b,c]=triangles[idx];
            const double bx=b.x-a.x,by=b.y-a.y,cx=c.x-a.x,cy=c.y-a.y,px=wx-a.x,py=wy-a.y;
            const double det=bx*cy-cx*by;
            if (std::abs(det)<1.e-12) continue;
            const double u=(px*cy-cx*py)/det,v=(bx*py-px*by)/det;
            if (u<-.00001||v<-.00001||u+v>1.00001) continue;
            double z=a.z+u*(b.z-a.z)+v*(c.z-a.z);
            double diff=std::abs(z-reference);
            if (diff<best) {best=diff; result=z;}
        }
        return std::isfinite(best);
    }

    double surfaceIntersection(CtPoint foot, CtPoint up, double reference, double lower, double upper) const {
        const double reach=std::max(std::abs(lower),std::abs(upper));
        const int firstX = x(foot.x - std::abs(up.x) * reach), lastX = x(foot.x + std::abs(up.x) * reach);
        const int firstY = y(foot.y - std::abs(up.y) * reach), lastY = y(foot.y + std::abs(up.y) * reach);
        double best=std::numeric_limits<double>::infinity(),travel=std::numeric_limits<double>::quiet_NaN();
        for (int j = firstY; j <= lastY; ++j) {
            for (int i = firstX; i <= lastX; ++i) {
                for (auto index : cells[size_t(j) * nx + i]) {
                    const double t=triangles[index].intersect(foot,up);
                    if (!std::isfinite(t) || t<lower || t>upper) continue;
                    const double deck = std::abs(foot.z + t * up.z - reference);
                    if (deck < best || (deck == best && std::abs(t) < std::abs(travel))) {
                        best = deck;
                        travel = t;
                    }
                }
            }
        }
        return travel;
    }
    double suspensionTravel(CtPoint foot,CtPoint up,double reference,double reach) const {
        const double travel=surfaceIntersection(foot,up,reference,-reach,reach);
        return std::isfinite(travel)?travel:0.;
    }
    float firstWheelHit(CtPoint origin,CtPoint segment) const {
        const int ax=x(origin.x), bx=x(origin.x+segment.x), ay=y(origin.y), by=y(origin.y+segment.y);
        const auto scenePoint=[&](CtPoint p){return Point3(float(p.x*unitsPerMetre),float(p.y*unitsPerMetre),float(p.z*unitsPerMetre));};
        const Point3 start=scenePoint(origin), direction=scenePoint(segment);
        float best=1.f;
        for (int j=std::min(ay,by);j<=std::max(ay,by);++j) {
            for (int i=std::min(ax,bx);i<=std::max(ax,bx);++i) {
                for (auto index:cells[size_t(j)*nx+i]) best=wheelFaces[index].nearest(start,direction,best);
            }
        }
        return best;
    }
};
class Progress {
    bool enabled;
    int previous=-1;
    std::chrono::steady_clock::time_point last{};
public:
    explicit Progress(bool on):enabled(on){if (enabled) host()->ProgressStart(L"OpenTraffic trace",TRUE,nullptr,nullptr);}
    ~Progress(){if (enabled) host()->ProgressEnd();}
    bool update(int pct,const wchar_t* phase) {
        if (!enabled) return true;
        auto now=std::chrono::steady_clock::now();
        if (previous!=pct || now-last>std::chrono::milliseconds(200)) {
            host()->ProgressUpdate(pct,true,phase);
            last=now; previous=pct;
        }
        return !host()->GetCancel();
    }
};
struct PreparedFallback {
    FallbackMotion motion;
    std::vector<std::shared_ptr<Motion>> parts;
};

template<size_t... I>
auto fallbackReducers(std::index_sequence<I...>) {
    return std::array{(static_cast<void>(I), ScalarCurveReducer(0.f))...};
}

struct SpringAxis {
    double position=0,velocity=0;
};
struct SpringStep {
    double positionDecay,velocityDecay,coupling,stiffness;
    SpringStep(double omega,double damping,double dt) {
        const double decay=std::exp(-damping*omega*dt);
        const double oscillation=omega*std::sqrt(1-damping*damping);
        coupling=decay*std::sin(oscillation*dt)/oscillation;
        const double cosine=decay*std::cos(oscillation*dt);
        positionDecay=cosine+damping*omega*coupling;
        velocityDecay=cosine-damping*omega*coupling;
        stiffness=omega*omega;
    }
    // Closed-form response to a support height or angle held over this timestep.
    void advance(SpringAxis& axis,double target) const {
        const double offset=axis.position-target;
        axis.position=target+positionDecay*offset+coupling*axis.velocity;
        axis.velocity=velocityDecay*axis.velocity-stiffness*coupling*offset;
    }
};
struct Suspension {
    SpringAxis pitch,roll,height;
    double prevSpeed=0,steer=0;
    Point3 previousForward=Point3(0,1,0);
};
std::vector<PreparedFallback> animate(const Snapshot& s,const std::vector<CtPose>& poses,const SurfaceGrid& ground,
                                     TimeValue start,int step,Progress& progress) {
    std::vector<PreparedFallback> result;
    result.reserve(s.vehicles.size());
    const double unitsPerMetre=1./unit(), dt=double(step)/TIME_TICKSPERSEC;
    for (size_t r=0;r<s.vehicles.size();++r) {
        if (!progress.update(72+int(26*r/s.vehicles.size()),L"Fitting wheels and suspension")) fail(L"Trace cancelled.");
        const Rig& rig=s.vehicles[r];
        auto* p=rig.block;
        int axles=p->GetInt(vehicle::AxleCount,start);
        std::array<double,3> radii{};
        std::array<CtPoint,6> centers{};
        auto& prepared=result.emplace_back();
        auto& motion=prepared.motion;
        motion.start=start;
        motion.step=step;
        motion.count=static_cast<uint32_t>(s.times.size());
        motion.nativeOffsets=hasNativeBinding(rig) || RigUsesNativeOffsets(rig.node);
        for (int a=0;a<axles;++a) {
            const Point3 authoredCenter=p->GetPoint3(vehicle::WheelPosition,start,a);
            auto pos=metres(authoredCenter);
            auto size=metres(p->GetPoint3(vehicle::WheelSize,start,a));
            radii[a]=std::max(.01,std::abs(size.z));
            centers[2*a]={-std::abs(pos.x),pos.y,pos.z};
            centers[2*a+1]={std::abs(pos.x),pos.y,pos.z};
            motion.wheels[a]=float(unitsPerMetre)*native(centers[2*a+1]);
            motion.bindingWheels[a]=authoredCenter;
        }
        auto& tracks=prepared.parts;
        tracks.reserve(rig.parts.size());
        for (size_t j=0;j<rig.parts.size();++j) {
            auto track=std::make_shared<Motion>(); track->start=start; track->step=step; track->world.reserve(s.times.size());
            tracks.push_back(std::move(track));
        }
        auto curves=fallbackReducers(std::make_index_sequence<kRigCurveChannelCount>{});
        const double rigidity=std::max(1.,double(p->GetFloat(vehicle::Rigidity,start)));
        const double naturalFrequency=std::sqrt(rigidity);
        const SpringStep heave(.97*naturalFrequency,.27,dt);
        const SpringStep tilt(.65*naturalFrequency,.50,dt);
        const double wheelbase=s.drivers[r].wheelbase;
        const double rearDistance=wheelbase-centers[0].y;
        const double guideArm=axles==3 && s.drivers[r].vehicleClass==CT_TRUCK && rearDistance>.05
            ? std::max(0.,centers[0].y) : 0.;
        const double guideWheelbase=rearDistance+guideArm;
        CtPoint previousGuide{};
        Point3 guideHeading(0.f,1.f,0.f);
        Suspension suspension;
        std::array<CtPoint,3> previousAxles{};
        double previousDistance = 0, frontRoll = 0, rearRoll = 0;
        for (size_t f=0;f<s.times.size();++f) {
            const auto& v=poses[f*s.vehicles.size()+r];
            Point3 forward=native(v.forward);
            double horizontal=std::hypot(forward.x,forward.y);
            if (horizontal<1e-7) fail(L"The solver returned a vertical or invalid vehicle heading.");
            double roadSlope=forward.z/horizontal;
            forward=Point3(float(forward.x/horizontal),float(forward.y/horizontal),0.f);
            // Chassis settling cannot turn the wheels. Measure axle travel only while
            // the driving solver is advancing the vehicle.
            const bool moving = f && v.distance > previousDistance;
            bool startAtRig=false;
            if (!f) {
                const auto& authored=s.drivers[r];
                Point3 facing(float(authored.forward.x),float(authored.forward.y),0.f);
                const double delta=std::hypot(v.position.x-authored.position.x,v.position.y-authored.position.y);
                startAtRig=delta<=authored.width*.5 && std::abs(v.position.z-authored.position.z)<=authored.height;
                if (startAtRig && Length(facing)>1e-5f && DotProd(forward,Normalize(facing))>.8f)
                    forward=Normalize(facing);
                guideHeading=forward;
            } else if (moving && guideArm>0.) {
                // Smooth the spline tangent over one tyre diameter as the truck advances.
                const double blend=-std::expm1(-(v.distance-previousDistance)/std::max(.10,2*radii[0]));
                const Point3 tangent=guideHeading+float(blend)*(forward-guideHeading);
                if (Length(tangent)>1e-5f) guideHeading=Normalize(tangent);
            }
            const CtPoint guide{v.position.x+guideArm*guideHeading.x,v.position.y+guideArm*guideHeading.y,v.position.z};
            if (f && rearDistance>.05 && wheelbase>.1) {
                forward=suspension.previousForward;
                if (moving) {
                    // The tandem follows inside the steering axle's path. Constrain the rear
                    // axle to roll along the body axis to recover both heading and body position.
                    Point3 delta(float(guide.x-previousGuide.x),float(guide.y-previousGuide.y),0.f);
                    if (Length(delta)>1e-7f) {
                        const Point3 travel=Normalize(delta);
                        forward=Normalize(float(guideWheelbase)*forward+delta);
                        suspension.steer=std::clamp(std::atan2(wheelbase*CrossProd(forward,travel).z,
                            guideWheelbase*DotProd(forward,travel)),-.8,.8);
                    }
                }
            } else if (f) {
                suspension.steer=v.steering;
            }
            previousGuide=guide;
            const double bodyX=guide.x-guideArm*forward.x,bodyY=guide.y-guideArm*forward.y;
            Point3 right(forward.y,-forward.x,0.f);
            for (int a = 0; a < axles; ++a) {
                const double along = centers[2*a].y;
                const CtPoint axle{bodyX + forward.x * along,
                    bodyY + forward.y * along, v.position.z + roadSlope * along};
                if (moving) {
                    const CtPoint previous = previousAxles[a];
                    const double travel = std::hypot(axle.x - previous.x, axle.y - previous.y, axle.z - previous.z);
                    const double angle = travel / radii[a];
                    if (a == 0) frontRoll += angle;
                    else rearRoll += angle / (axles - 1);
                }
                previousAxles[a] = axle;
            }
            previousDistance = v.distance;
            std::array<double,6> contact{};
            int hits=0;
            double sumX=0,sumY=0,sumZ=0,sumXZ=0,sumYZ=0,sumX2=0,sumY2=0,sumXY=0;
            for (int k=0;k<axles*2;++k) {
                const auto& c=centers[k];
                double x=bodyX+right.x*c.x+forward.x*c.y,y=bodyY+right.y*c.x+forward.y*c.y;
                double z=v.position.z+roadSlope*c.y;
                const bool hit=ground.height(x,y,z,z);
                contact[k]=z;
                if (!ground.present() || hit) {
                    z-=c.z-radii[k/2];
                    ++hits; sumX+=c.x;sumY+=c.y;sumZ+=z;sumXZ+=c.x*z;sumYZ+=c.y*z;sumX2+=c.x*c.x;sumY2+=c.y*c.y;
                    sumXY+=c.x*c.y;
                }
            }
            double sx=0,sy=roadSlope,z=v.position.z;
            if (hits) {
                const double dX=sumX2-sumX*sumX/hits,dY=sumY2-sumY*sumY/hits;
                const double xy=sumXY-sumX*sumY/hits;
                const double xz=sumXZ-sumX*sumZ/hits,yz=sumYZ-sumY*sumZ/hits;
                const double determinant=dX*dY-xy*xy;
                if (determinant>1e-7) {
                    sx=(xz*dY-yz*xy)/determinant;
                    sy=(yz*dX-xz*xy)/determinant;
                } else if (dY>dX && dY>.001) sy=yz/dY;
                else if (dX>.001) sx=xz/dX;
                z=(sumZ-sx*sumX-sy*sumY)/hits;
            }
            double accel=f?(v.speed-suspension.prevSpeed)/dt:0;
            double yaw=f?std::atan2(CrossProd(suspension.previousForward,forward).z,DotProd(suspension.previousForward,forward))/dt:0;
            double pitch=sy+std::clamp(accel*.40/rigidity,-.12,.12);
            double roll=sx-std::clamp(v.speed*yaw*2.5/rigidity,-.22,.22);
            if (!f) {
                suspension.height.position=startAtRig?s.drivers[r].position.z:v.position.z;
                if (startAtRig) {
                    Matrix3 initial=rig.node->GetNodeTM(start);
                    const Point3 x=Normalize(initial.GetRow(0)),y=Normalize(initial.GetRow(1));
                    suspension.pitch.position=y.z/std::max(.25,std::hypot(double(y.x),double(y.y)));
                    suspension.roll.position=x.z/std::max(.25,std::hypot(double(x.x),double(x.y)));
                }
            } else {
                tilt.advance(suspension.pitch,pitch);
                tilt.advance(suspension.roll,roll);
                if (hits) {
                    // Contacts are available after the initial 40 Hz solver step.
                    const double contactTime=s.times[f]-s.times.front()-1./40;
                    if (contactTime>=dt) heave.advance(suspension.height,z);
                    else if (contactTime>0) SpringStep(.97*naturalFrequency,.27,contactTime).advance(suspension.height,z);
                }
                else {
                    suspension.height.position+=suspension.height.velocity*dt-.5*9.81*dt*dt;
                    suspension.height.velocity-=9.81*dt;
                }
            }
            suspension.previousForward=forward; suspension.prevSpeed=v.speed;
            Matrix3 body;
            Point3 xAxis=Normalize(Point3(right.x,right.y,float(suspension.roll.position)));
            Point3 yGuess=Normalize(Point3(forward.x,forward.y,float(suspension.pitch.position)));
            Point3 up=Normalize(CrossProd(xAxis,yGuess));
            body.SetRow(0,xAxis); body.SetRow(1,Normalize(CrossProd(up,xAxis))); body.SetRow(2,up);
            body.SetTrans(Point3(float(bodyX*unitsPerMetre),float(bodyY*unitsPerMetre),float(suspension.height.position*unitsPerMetre)));
            std::array<float,6> extensions{};
            for (int k=0;k<axles*2;++k) {
                const int a=k/2;
                const Point3 axleLocal=float(unitsPerMetre)*native(centers[k]);
                const auto foot=metres((axleLocal-Point3(0.f,0.f,float(radii[a]*unitsPerMetre)))*body);
                const double reach=std::abs(contact[k]-foot.z)/std::max(.25f,std::abs(up.z))+2*radii[a];
                double extension=0;
                if (ground.present()) {
                    // Prefer the deck used for body fitting when the vertical probe missed.
                    extension=ground.suspensionTravel(foot,vector(up),contact[k],reach);
                } else {
                    const double along=(foot.x-bodyX)*forward.x+(foot.y-bodyY)*forward.y;
                    const double rate=up.z-roadSlope*(up.x*forward.x+up.y*forward.y);
                    if (std::abs(rate)>1e-8) {
                        const double planarTravel=(v.position.z+roadSlope*along-foot.z)/rate;
                        if (std::isfinite(planarTravel) && std::abs(planarTravel)<=reach) extension=planarTravel;
                    }
                }
                extensions[k]=float(extension*unitsPerMetre);
            }
            const float frontSpin=float(std::remainder(-frontRoll,2*std::numbers::pi));
            const float rearSpin=float(std::remainder(-rearRoll,2*std::numbers::pi));
            const float steer=float(suspension.steer);
            const auto tick=static_cast<TimeValue>(start+static_cast<int64_t>(f)*step);
            size_t channel=0;
            for (int row=0;row<4;++row) {
                const Point3 value=body.GetRow(row);
                for (int axis=0;axis<3;++axis) curves[channel++].Add({value[axis],tick});
            }
            for (float extension:extensions) curves[channel++].Add({extension,tick});
            curves[channel++].Add({-frontSpin,tick});
            curves[channel++].Add({-rearSpin,tick});
            curves[channel].Add({-steer,tick});
            for (size_t j=0;j<rig.parts.size();++j) {
                const auto& part=rig.parts[j].info;
                const Matrix3& rest=motion.nativeOffsets && part.useOwnerOffsets ? part.offset : part.rest;
                Matrix3 world=rest*body;
                if (part.index) {
                    const int k=part.index-1;
                    Point3 axleLocal=float(unitsPerMetre)*native(centers[k]);
                    Matrix3 wheel=rest*TransMatrix(-axleLocal);
                    axleLocal.z+=extensions[k];
                    world=wheel*RotateXMatrix(k<2?frontSpin:rearSpin)*RotateZMatrix(k<2?steer:0.f)
                        *TransMatrix(axleLocal)*body;
                }
                tracks[j]->world.push_back(world);
            }
        }
        for (auto& curve:curves) curve.Finish();
        motion.curves=MakeRigCurves(curves);
        if (!motion.curves) fail(L"Could not store the vehicle's fallback animation.");
    }
    return result;
}
DriveRig drivingRig(const Rig& rig,const CtVehicle& settings,TimeValue start) {
    DriveRig model{settings,{},hasNativeBinding(rig)};
    auto& shape=model.suspension;
    shape.halfLength=settings.length*.5;
    shape.halfWidth=settings.width*.5;
    shape.height=settings.height;
    shape.rigidity=std::max(0.,double(rig.block->GetFloat(vehicle::Rigidity,start)));
    const int axles=rig.block->GetInt(vehicle::AxleCount,start);
    shape.wheelCount=size_t(axles)*2;
    for (int a=0;a<axles;++a) {
        const auto center=metres(rig.block->GetPoint3(vehicle::WheelPosition,start,a));
        const auto size=metres(rig.block->GetPoint3(vehicle::WheelSize,start,a));
        for (int side=0;side<2;++side)
            shape.wheels[2*a+side]={{side?center.x:-center.x,center.y,center.z},std::abs(size.x),std::abs(size.y)};
    }
    return model;
}

void applyRigCurves(const std::vector<Rig>& rigs,std::vector<PreparedRigCurves>& results) {
    if (results.size()!=rigs.size() || std::any_of(results.begin(),results.end(),[](const auto& c){return !c;}))
        fail(L"Trace did not produce animation for every vehicle.");
    Edit change;
    for (size_t i=0;i<rigs.size();++i) {
        if (!SetRigCurves(rigs[i].node,std::move(results[i]),hasNativeBinding(rigs[i])))
            fail(L"Could not store the vehicle animation.");
        for (const auto& member:rigs[i].parts)
            if (!UseRigCurves(member.node)) fail(L"A vehicle binding changed during trace.");
    }
    change.commit(L"OpenTraffic trace");
    repaint();
}
} // namespace
int Trace(int first,int last,int samples,std::optional<unsigned> seed,bool showProgress) {
    return action([&]{
        Progress progress(showProgress);
        auto s=capture(first,last,samples);
        int step=GetTicksPerFrame()/samples;
        TimeValue start=first*GetTicksPerFrame();
        auto* surface=CurrentSurface();
        // Imported rigs need wheel contact and random placement across the road network.
        // The authored-start solver would queue them around their setup positions.
        if (s.hasLegacyRig && !surface) fail(L"Pick a road surface, then click Trace.");
        bool independentSignals=s.controls.size()==s.trafficLights.size();
        if (independentSignals && !s.trafficLights.empty() && s.canStoreRigCurves &&
            hasNativeBinding(s.vehicles.front())) {
            // Authored rigs on shifted or reversed lanes use the same lane geometry as their viewport preview.
            independentSignals=std::none_of(s.roads.begin(),s.roads.end(),[](const CtRoad& r) {
                return r.shift!=0. || (r.flags&CT_ROAD_REVERSE);
            });
        }
        const bool single=s.vehicles.size()==1 && s.crosses.empty() && independentSignals;
        const bool supported=single || (s.hasLegacyRig && s.crossPolylines.size()==s.crosses.size());
        if (s.canStoreRigCurves && supported && surface && s.driveRoads.size()==s.roads.size() && last-first>=2) {
            RandGenerator random;
            std::vector<DriveActorState> states;
            states.reserve(s.vehicles.size());
            if (seed) random.srand(*seed==7?1:*seed);
            else random=UtilityTraceRandom();
            std::vector<DriveRig> models;
            models.reserve(s.vehicles.size());
            for (size_t i=0;i<s.vehicles.size();++i) {
                const auto& rig=s.vehicles[i];
                models.push_back(drivingRig(rig,s.drivers[i],start));
                auto& state=states.emplace_back();
                if (seed || !ReadRigActorState(rig.node,state)) state.phase=DrawActorPhase(random);
            }
            // Legacy rigs use the frame-zero mesh. New bindings use their authored start pose.
            SurfaceGrid contact(surface,s.hasLegacyRig?0:start,true);
            ReadDriveSignals readSignals;
            if (!s.trafficLights.empty()) {
                readSignals=[&](TimeValue tick,float kmhPerUnitPerSecond,DriveSignalLayers& layers) {
                    for (size_t depth=0;depth<layers.size();++depth) {
                        auto& layer=layers[depth];
                        layer.clear();
                        const TimeValue at=SignalForecastTime(tick,depth);
                        for (const auto& light:s.trafficLights) {
                            layer.push_back(MakeDriveSignal(light.node->GetObjTMAfterWSM(at),light.halfWidth,
                                light.halfLength,SignalGreenAt(light.block,at),depth,kmhPerUnitPerSecond));
                        }
                    }
                };
            }
            const auto wheelHit=[&](CtPoint p,CtPoint d){return contact.firstWheelHit(p,d);};
            const auto report=[&](double f){return progress.update(5+int(f*92),L"Simulating vehicles and wheel contact");};
            std::vector<PreparedRigCurves> results;
            if (single) {
                auto curves=DriveOnRoad(s.driveRoads,models.front(),start,last*GetTicksPerFrame(),
                    GetTicksPerFrame(),1./unit(),random,states.front(),wheelHit,report,readSignals);
                if (curves) results.push_back(std::move(curves));
            } else {
                std::vector<ct_reference_road::Crossing> crossings;
                crossings.reserve(s.crosses.size());
                for (size_t i=0;i<s.crosses.size();++i) {
                    const auto& p=s.crossPolylines[i];
                    const auto& c=s.crosses[i];
                    crossings.push_back({p.data(),p.size(),bool(c.flags&CT_CROSS_CLOSED),bool(c.flags&CT_TURN_LEFT),
                        bool(c.flags&CT_TURN_RIGHT),float(c.speed),float(c.speed*3.6)});
                }
                ReadFleetControls readControls=[&](TimeValue tick,std::vector<FleetControl>& controls) {
                    controls.resize(s.fleetControls.size());
                    for (size_t i=0;i<controls.size();++i) {
                        const auto& [source,kind]=s.fleetControls[i];
                        auto& control=controls[i];
                        control.halfWidth=source.halfWidth; control.halfLength=source.halfLength;
                        control.kind=kind;
                        if (kind==FleetControlKind::SpeedLimiter) control.speedKmhByLayer.emplace();
                        for (size_t depth=0;depth<control.poses.size();++depth) {
                            const auto at=SignalForecastTime(tick,depth);
                            control.poses[depth]=source.node->GetObjTMAfterWSM(at);
                            if (control.speedKmhByLayer)
                                (*control.speedKmhByLayer)[depth]=source.block->GetFloat(helper::Speed,at);
                        }
                        control.speedKmh=0.f;
                    }
                };
                results=DriveFleet(s.driveRoads,models,start,last*GetTicksPerFrame(),GetTicksPerFrame(),1./unit(),random,
                    states,wheelHit,report,readSignals,crossings,s.spawnObstacles,readControls,s.specialStrips);
            }
            if (!results.empty()) {
                if (!progress.update(99,L"Applying animation")) fail(L"Trace cancelled.");
                applyRigCurves(s.vehicles,results);
                if (!seed) {
                    for (size_t i=0;i<s.vehicles.size();++i)
                        StoreRigActorState(s.vehicles[i].node,states[i]);
                    UtilityTraceRandom()=random;
                }
                return finishTrace(s,last-first+1);
            }
        }
        size_t partCount=0;
        for (const auto& rig:s.vehicles) partCount+=rig.parts.size();
        // The shared fallback keeps both its encoded curves and evaluation keys.
        // Only the rig being encoded also holds the curve reducers' working keys.
        const uint64_t curveBytes=2*kRigCurveChannelCount*sizeof(TraceKey);
        const uint64_t fallbackBytes=uint64_t(s.times.size())
            *(s.vehicles.size()*(sizeof(CtPose)+curveBytes)+partCount*sizeof(Matrix3)+curveBytes);
        MEMORYSTATUSEX available{sizeof(MEMORYSTATUSEX)};
        if (GlobalMemoryStatusEx(&available) && fallbackBytes>std::min(available.ullAvailPhys,available.ullAvailPageFile))
            fail(L"The body, wheel and fallback curve samples for this trace exceed available memory.");
        SurfaceGrid ground(surface,start);
        CtScene input{s.points.data(),unsigned(s.points.size()),s.roads.data(),unsigned(s.roads.size()),s.crosses.data(),unsigned(s.crosses.size()),
            s.controls.data(),unsigned(s.controls.size()),s.drivers.data(),unsigned(s.drivers.size()),s.times.data(),unsigned(s.times.size()),
            s.signals.data(),unsigned(s.signals.size()),seed.value_or(7)};
        if (s.times.size()>std::numeric_limits<size_t>::max()/s.vehicles.size()) fail(L"Requested trace exceeds available memory.");
        std::vector<CtPose> poses(s.times.size()*s.vehicles.size());
        char message[640]{};
        auto callback=[](double fraction,void* context)->int{
            return static_cast<Progress*>(context)->update(5+int(fraction*65),L"Simulating drivers")?1:0;
        };
        int rc=ct_simulate_progress(&input,poses.data(),poses.size(),message,sizeof(message),callback,&progress);
        if (rc) { std::string err(message); fail(std::wstring(err.begin(),err.end())); }
        auto tracks=animate(s,poses,ground,start,step,progress);
        if (!progress.update(99,L"Applying animation")) fail(L"Trace cancelled.");
        Edit change;
        for (size_t i=0;i<s.vehicles.size();++i) {
            const auto& rig=s.vehicles[i];
            auto& prepared=tracks[i];
            if (!SetFallbackMotion(rig.node,std::move(prepared.motion))) fail(L"Could not store the vehicle's fallback animation.");
            for (size_t j=0;j<rig.parts.size();++j) {
                const auto& part=rig.parts[j];
                if (!SetPartMotion(part.node,std::move(prepared.parts[j]),&part.info))
                    fail(L"A vehicle binding changed during trace.");
            }
        }
        change.commit(L"OpenTraffic trace"); repaint();
        return finishTrace(s,last-first+1);
    });
}
int ResetTrace() {
    return action([&]{
        auto all=rigs(nodes());
        if (all.empty()) fail(L"The scene has no OpenTraffic vehicle helpers.");
        int count=0;
        Edit change;
        for (const auto& r:all) {
            if (!ClearRigMotion(r.node)) fail(L"A vehicle helper changed during reset.");
            for (const auto& p:r.parts) {
                if (!SetPartMotion(p.node,{})) fail(L"A vehicle binding changed during reset.");
                ++count;
            }
        }
        change.commit(L"Reset OpenTraffic motion"); repaint();
        SetStatus(L"Restored "+std::to_wstring(all.size())+L" vehicles to their setup positions.");
        return count ? count : static_cast<int>(all.size());
    });
}
} // namespace ct
