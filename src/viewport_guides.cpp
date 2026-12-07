#include "viewport_guides.h"
#include "classes.h"
#include "road_model.hpp"

#include <modstack.h>
#include <linshape.h>
#include <notifyParams.h>
#include <notify.h>
#include <polyshp.h>
#include <algorithm>
#include <functional>
#include <optional>
#include <unordered_set>

namespace ct {
namespace {
using namespace ct_reference_road;

std::unordered_set<Modifier*> layers;
bool registered = false;
bool notifying = false;
std::optional<TimeValue> junctionTime;
Modifier* pendingJunction = nullptr;

void invalidateLayers(Kind kind) {
    // Notifying a stacked modifier can reenter this function.
    if (!registered || notifying) return;
    notifying = true;
    std::vector<AnimHandle> handles;
    for (auto* mod : layers)
        if (KindOf(mod)==kind) handles.push_back(Animatable::GetHandleByAnim(mod));
    for (auto handle : handles) {
        auto* mod=static_cast<Modifier*>(Animatable::GetAnimByHandle(handle));
        if (layers.contains(mod)) mod->NotifyDependents(FOREVER,PART_GEOM|PART_TOPO,REFMSG_CHANGE);
    }
    notifying = false;
}

void finishJunctionPreview() {
    if (!junctionTime) return;
    junctionTime.reset();
    invalidateLayers(Kind::Road);
}

struct GuideTimeChange final : TimeChangeCallback {
    void TimeChanged(TimeValue t) override {
        pendingJunction=nullptr;
        if (junctionTime && t!=*junctionTime) finishJunctionPreview();
    }
} guideTimeChange;

bool derived(SClass_ID id) {
    return id == GEN_DERIVOB_CLASS_ID || id == DERIVOB_CLASS_ID || id == WSM_DERIVOB_CLASS_ID;
}

Point3 point(Vec3 p) { return Point3(p.x, p.y, p.z); }
Vec3 vec(Point3 p) { return {p.x, p.y, p.z}; }

struct GuidePath {
    std::vector<Vec3> points;
    bool closed = false;
};

struct GuideLayer {
    bool isRoad;
    Road road{};
    Crossing cross{};

    Road roadOn(const GuidePath& path) const {
        Road result = road;
        result.points = path.points.data();
        result.count = path.points.size();
        result.closed = path.closed;
        return result;
    }

    Crossing crossOn(const GuidePath& path) const {
        Crossing result = cross;
        result.points = path.points.data();
        result.count = path.points.size();
        result.closed = path.closed;
        return result;
    }
};

using EmitPath = std::function<void(std::span<const Point3>, bool)>;

GuideLayer readLayer(Modifier* mod) {
    auto* p = Params(mod);
    GuideLayer layer{KindOf(mod) == Kind::Road};
    // The width controller is editable at every frame. The guide uses the frame-zero layout.
    if (layer.isRoad) {
        layer.road.forwardLanes = unsigned(std::clamp(p->GetInt(road::Forward,0),0,32));
        layer.road.backwardLanes = unsigned(std::clamp(p->GetInt(road::Backward,0),0,32));
        layer.road.reverse = p->GetInt(road::Reverse,0) != 0;
        layer.road.width = p->GetFloat(road::LaneWidth,0);
        layer.road.shift = p->GetFloat(road::Shift,0);
    } else {
        layer.cross.left = p->GetInt(cross::Left,0) != 0;
        layer.cross.right = p->GetInt(cross::Right,0) != 0;
    }
    return layer;
}

bool followsTrafficLayer(Modifier* mod,ModContext& context) {
    IDerivedObject* stack=nullptr;
    int index=0;
    mod->GetIDerivedObject(&context,stack,index);
    while (stack) {
        for (int i=index+1;i<stack->NumModifiers();++i) {
            auto* previous=stack->GetModifier(i);
            if (previous->IsEnabled() && previous->IsEnabledInViews()) return layers.contains(previous);
        }
        auto* input=stack->GetObjRef();
        if (!input || input->SuperClassID()!=WSM_DERIVOB_CLASS_ID) break;
        stack=static_cast<IDerivedObject*>(input);
        index=-1;
    }
    return false;
}

std::vector<GuidePath> pathsFrom(ShapeObject& shape, const Matrix3& tm, TimeValue t,bool sampleGuide=false) {
    PolyShape poly;
    shape.MakePolyShape(t,poly,PSHAPE_BUILTIN_STEPS,FALSE);
    std::vector<GuidePath> result;
    for (int i = 0; i < poly.numLines; ++i) {
        const auto& line = poly.lines[i];
        GuidePath path;
        path.closed = line.IsClosed() != FALSE;
        path.points.reserve(line.numPts);
        for (int j = 0; j < line.numPts; ++j) {
            const auto v = vec(line.pts[j].p * tm);
            if (path.points.empty() || !(path.points.back() == v)) path.points.push_back(v);
        }
        if (path.closed && path.points.size()>1 && path.points.front()==path.points.back()) path.points.pop_back();
        if (path.points.size()<2) continue;
        if (sampleGuide) {
            // The 2024 guide spline has five interpolation steps between its corner knots.
            // These intermediate points affect offsets when a tight chevron folds back on itself.
            std::vector<Vec3> samples;
            const size_t segments=path.points.size()-size_t(!path.closed);
            samples.reserve(segments*6+size_t(!path.closed));
            for (size_t j=0;j<segments;++j) {
                const Point3 a=point(path.points[j]),b=point(path.points[(j+1)%path.points.size()]);
                for (int k=0;k<6;++k) samples.push_back(vec(a+(b-a)*(float(k)/6.f)));
            }
            if (!path.closed) samples.push_back(path.points.back());
            path.points=std::move(samples);
        }
        result.push_back(std::move(path));
    }
    return result;
}

struct RoadInput {
    GuidePath path;
    unsigned forward, backward;
    bool reverse;
    float width, shift;
    Road road() const {
        Road r{};
        r.points=path.points.data(); r.count=path.points.size(); r.closed=path.closed;
        r.forwardLanes=forward; r.backwardLanes=backward; r.reverse=reverse; r.width=width; r.shift=shift;
        return r;
    }
};

std::vector<RoadInput> junctionInputs(TimeValue t) {
    struct Owners final : DependentEnumProc {
        std::vector<INode*> nodes;
        int proc(ReferenceMaker* owner) override {
            if (owner->SuperClassID()!=BASENODE_CLASS_ID) return DEP_ENUM_CONTINUE;
            nodes.push_back(static_cast<INode*>(owner));
            return DEP_ENUM_SKIP;
        }
    } owners;
    for (Modifier* mod : layers)
        if (KindOf(mod)==Kind::Road) mod->DoEnumDependents(&owners);
    std::sort(owners.nodes.begin(),owners.nodes.end(),[](INode* a,INode* b){return a->GetHandle()<b->GetHandle();});
    owners.nodes.erase(std::unique(owners.nodes.begin(),owners.nodes.end()),owners.nodes.end());
    std::vector<RoadInput> result;
    for (auto* node : owners.nodes) {
        if (node->IsNodeHidden() || node->IsHidden(GetCOREInterface()->GetHideByCategoryFlags())) continue;
        Matrix3 tm;
        auto* shape=GuideSource(node,t,tm);
        if (!shape) continue;
        auto paths=pathsFrom(*shape,tm,t);
        for (auto* obj=node->GetObjOrWSMRef(); obj && derived(obj->SuperClassID());) {
            auto* stack=static_cast<IDerivedObject*>(obj);
            for (int i=0;i<stack->NumModifiers();++i) {
                auto* mod=stack->GetModifier(i);
                if (!layers.contains(mod) || KindOf(mod)!=Kind::Road || !mod->IsEnabled() || !mod->IsEnabledInViews()) continue;
                const auto r=readLayer(mod).road;
                for (const auto& path : paths)
                    result.push_back({path,r.forwardLanes,r.backwardLanes,r.reverse,r.width,r.shift});
            }
            obj=stack->GetObjRef();
        }
    }
    return result;
}

std::array<Point3,3> arrow(Point3 center, Point3 travel, Point3 lateral) {
    const float size = Length(lateral) * .3f;
    return {center - lateral * .3f, center + travel * size, center + lateral * .3f};
}

void roadPaths(const Road& r, const EmitPath& emit) {
    if (!(r.width > 0) || !(r.forwardLanes || r.backwardLanes)) return;
    std::vector<Point3> sides(r.count), edge(r.count + size_t(r.closed));
    for (size_t i = 0; i < r.count; ++i) {
        const auto p = point(r.points[i]);
        const auto next = point(r.points[(i + 1) % r.count]);
        const auto prev = point(r.points[(i + r.count - 1) % r.count]);
        const auto in = !r.closed && i == 0 ? next - p : p - prev;
        const auto out = !r.closed && i + 1 == r.count ? in : next - p;
        sides[i] = point(LaneOffset(vec(in), vec(out), 1.f));
    }
    const int first = -int(r.forwardLanes), last = int(r.backwardLanes);
    for (int lane = first; lane <= last; ++lane) {
        const float offset = r.shift + lane * r.width;
        for (size_t i = 0; i < r.count; ++i) edge[i] = point(r.points[i]) + sides[i] * offset;
        if (r.closed) edge.back() = edge.front();
        emit(edge,r.closed);
        if (lane == last) continue;
        for (size_t i : {size_t(0), r.count - 1}) {
            if (r.closed && i != 0) continue;
            const auto tangent = Normalize(i == 0 ? point(r.points[1]) - point(r.points[0])
                                                   : point(r.points[i]) - point(r.points[i-1]));
            const Point3 lateral = Normalize(Point3(-tangent.y, tangent.x, 0.f)) * r.width;
            emit(arrow(edge[i] + sides[i] * (.5f * r.width), (lane < 0) != r.reverse ? tangent : -tangent, lateral),false);
        }
    }
}

struct JunctionGuides final : CrossingVisitor {
    const EmitPath& emit;
    explicit JunctionGuides(const EmitPath& emit) : emit(emit) {}
    void portal(const CrossingPortal& p) override {
        for (unsigned i = 0; i < p.lanes; ++i)
            emit(arrow(point(p.point) + point(p.lateral) * (i + .5f), point(p.forward), point(p.lateral)),false);
    }
    void turn(const TurnEdge& right, const TurnEdge& left, unsigned) override {
        for (const TurnEdge* edge : {&right, &left}) {
            std::array<Point3, std::tuple_size_v<TurnEdge>> vertices;
            std::transform(edge->begin(), edge->end(), vertices.begin(), point);
            emit(vertices,false);
        }
    }
};

void applyLayer(const GuideLayer& layer, const GuidePath& input, std::span<const Road> roads,
                const EmitPath& emit) {
    if (layer.isRoad) {
        roadPaths(layer.roadOn(input),emit);
    } else {
        JunctionGuides junction(emit);
        VisitCrossing(layer.crossOn(input),roads,junction);
    }
}

// Interactive road parameter and transform changes arrive through the modifier itself.
// These scene notifications cover membership changes without evaluating nodes during teardown.
constexpr int roadNodeEvents[]={NOTIFY_NODE_CREATED,NOTIFY_NODE_CLONED,NOTIFY_NODE_HIDE,
    NOTIFY_NODE_UNHIDE,NOTIFY_NODE_LINKED,NOTIFY_NODE_UNLINKED,NOTIFY_SCENE_PRE_DELETED_NODE};
void roadNodeChanged(void*,NotifyInfo* info) {
    auto* node=GetNotifyParam<NOTIFY_NODE_CREATED,NOTIFY_NODE_CLONED,NOTIFY_NODE_HIDE,NOTIFY_NODE_UNHIDE,
                              NOTIFY_NODE_LINKED,NOTIFY_NODE_UNLINKED,NOTIFY_SCENE_PRE_DELETED_NODE>(info);
    if (!node) return;
    for (auto* object=node->GetObjOrWSMRef(); object && derived(object->SuperClassID());) {
        auto* stack=static_cast<IDerivedObject*>(object);
        for (int i=0;i<stack->NumModifiers();++i)
            if (layers.contains(stack->GetModifier(i)) && KindOf(stack->GetModifier(i))==Kind::Road) {
                InvalidateCrossings();
                return;
            }
        object=stack->GetObjRef();
    }
}
void roadStackChanged(void*,NotifyInfo* info) {
    auto* change=GetNotifyParam<NOTIFY_POST_MODIFIER_ADDED,NOTIFY_PRE_MODIFIER_DELETED>(info);
    if (!change || !layers.contains(change->mod)) return;
    if (KindOf(change->mod)==Kind::Road) {
        InvalidateCrossings();
    } else if (info->intcode==NOTIFY_POST_MODIFIER_ADDED) {
        // Applying Cross in an already-active stack keeps the lanes. Opening a newly
        // attached Cross on a different node briefly reveals the authored road splines.
        pendingJunction=change->node && !change->node->Selected() ? change->mod : nullptr;
    } else if (pendingJunction==change->mod) {
        pendingJunction=nullptr;
    }
}
constexpr int sceneChangeEvents[]={NOTIFY_SYSTEM_POST_NEW,NOTIFY_SYSTEM_POST_RESET,NOTIFY_FILE_POST_OPEN};
void sceneChanged(void*,NotifyInfo* info) {
    if (info->intcode==NOTIFY_FILE_POST_OPEN) {
        const auto* file=GetNotifyParam<NOTIFY_FILE_POST_OPEN>(info);
        if (file && file->fileIOType!=IOTYPE_MAX) return;
    }
    pendingJunction=nullptr;
    finishJunctionPreview();
}
void onMaxShutdown(void*, NotifyInfo*) {
    if (!registered) return;
    registered=false;
    pendingJunction=nullptr;
    junctionTime.reset();
    GetCOREInterface()->UnRegisterTimeChangeCallback(&guideTimeChange);
    for (int code : sceneChangeEvents) UnRegisterNotification(sceneChanged,nullptr,code);
    for (int code : roadNodeEvents) UnRegisterNotification(roadNodeChanged,nullptr,code);
    UnRegisterNotification(roadStackChanged,nullptr,NOTIFY_POST_MODIFIER_ADDED);
    UnRegisterNotification(roadStackChanged,nullptr,NOTIFY_PRE_MODIFIER_DELETED);
}

}

ShapeObject* GuideSource(INode* node,TimeValue t,Matrix3& tm) {
    // At the bottom of the WSM stack the input is still in object space.
    // If an earlier WSM deformed it, its returned ObjectState carries its own TM.
    Object* obj=node->GetObjOrWSMRef();
    IDerivedObject* bottom=nullptr;
    int index=0;
    while (obj && obj->SuperClassID()==WSM_DERIVOB_CLASS_ID) {
        auto* stack=static_cast<IDerivedObject*>(obj);
        for (int i=0;i<stack->NumModifiers();++i)
            if (layers.contains(stack->GetModifier(i)) && stack->GetModifier(i)->IsEnabled()) {bottom=stack; index=i;}
        obj=stack->GetObjRef();
    }
    ObjectState state;
    auto* beneath=bottom?bottom->GetObjRef():nullptr;
    if (bottom && (index+1<bottom->NumModifiers() ||
                   (beneath && beneath->SuperClassID()==WSM_DERIVOB_CLASS_ID))) {
        state=index+1<bottom->NumModifiers()?bottom->Eval(t,index+1):beneath->Eval(t);
        tm=state.GetTM()?*state.GetTM():Matrix3::Identity;
    } else {
        auto* object=node->GetObjectRef();
        if (!object) return nullptr;
        state=object->Eval(t);
        tm=node->GetObjTMBeforeWSM(t);
    }
    return state.obj && state.obj->IsShapeObject()?static_cast<ShapeObject*>(state.obj):nullptr;
}

void BuildGuideShape(Modifier* mod,ModContext& context,TimeValue t,ObjectState* os) {
    if (!os || !os->obj || !os->obj->IsShapeObject() || !Params(mod)) return;
    // On attachment Max 2024 displays the incoming road spline until the first edit or time change.
    if (KindOf(mod)==Kind::Road && junctionTime==t) {
        Matrix3 identity=Matrix3::Identity;
        os->ApplyTM(&identity,Interval(t,t));
        return;
    }
    auto* source=static_cast<ShapeObject*>(os->obj);
    const auto tm=os->GetTM()?*os->GetTM():Matrix3::Identity;
    const bool sampleGuide=source->ClassID()==linearShapeClassID && followsTrafficLayer(mod,context);
    const auto paths=pathsFrom(*source,tm,t,sampleGuide);
    const auto layer=readLayer(mod);
    const auto inputs=layer.isRoad?std::vector<RoadInput>{}:junctionInputs(t);
    std::vector<Road> roads;
    for (const auto& input : inputs) roads.push_back(input.road());
    constexpr size_t maxVertices=250000;
    size_t count=0;
    bool overflow=false;
    std::vector<PolyLine> lines;
    for (const auto& path : paths) {
        applyLayer(layer,path,roads,[&](std::span<const Point3> vertices,bool closed) {
            if (closed) vertices=vertices.first(vertices.size()-1);
            if (vertices.size()>maxVertices-count) {overflow=true;return;}
            if (overflow || vertices.size()<2) return;
            count+=vertices.size();
            auto& line=lines.emplace_back();
            if (!line.SetNumPts(int(vertices.size()),FALSE)) { overflow=true;return; }
            for (size_t j=0;j<vertices.size();++j) line.pts[j]=PolyPt(vertices[j],POLYPT_KNOT);
            if (closed) line.Close();
        });
        if (overflow) return;
    }
    auto* output=new LinearShape;
    output->CopyBaseData(*source);
    if (!lines.empty()) output->shape.Append(lines.data(),unsigned(lines.size()),true);
    output->shape.UpdateSels();
    output->shape.InvalidateGeomCache(FALSE);
    Interval valid=source->ChannelValidity(t,GEOM_CHAN_NUM)&source->ChannelValidity(t,TOPO_CHAN_NUM)&os->tmValid();
    if (!layer.isRoad || junctionTime) valid&=Interval(t,t);
    for (auto channel : {GEOM_CHAN_NUM,TOPO_CHAN_NUM,TEXMAP_CHAN_NUM,MTL_CHAN_NUM,
                         SELECT_CHAN_NUM,SUBSEL_TYPE_CHAN_NUM,DISP_ATTRIB_CHAN_NUM})
        output->SetChannelValidity(channel,valid);
    os->obj=output;
    os->SetTM(nullptr,FOREVER);
}

void RegisterGuideLayer(Modifier* mod) { layers.insert(mod); }
void InvalidateCrossings() {
    invalidateLayers(Kind::Cross);
}
void JunctionPanelOpened(Modifier* mod) {
    if (pendingJunction!=mod) return;
    pendingJunction=nullptr;
    junctionTime=GetCOREInterface()->GetTime();
    invalidateLayers(Kind::Road);
}
void JunctionEdited() {
    if (!notifying) finishJunctionPreview();
}
void UnregisterGuideLayer(Modifier* mod) {
    if (pendingJunction==mod) pendingJunction=nullptr;
    layers.erase(mod);
}
void RegisterGuideDisplay() {
    GetCOREInterface()->RegisterTimeChangeCallback(&guideTimeChange);
    for (int code : sceneChangeEvents) RegisterNotification(sceneChanged,nullptr,code);
    for (int code : roadNodeEvents) RegisterNotification(roadNodeChanged,nullptr,code);
    RegisterNotification(roadStackChanged,nullptr,NOTIFY_POST_MODIFIER_ADDED);
    RegisterNotification(roadStackChanged,nullptr,NOTIFY_PRE_MODIFIER_DELETED);
    registered=true;
    RegisterNotification(onMaxShutdown,nullptr,NOTIFY_SYSTEM_SHUTDOWN);
}
void UnregisterGuideDisplay() {
    UnRegisterNotification(onMaxShutdown,nullptr,NOTIFY_SYSTEM_SHUTDOWN);
    onMaxShutdown(nullptr,nullptr);
}
}
