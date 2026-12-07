#include "viewport_guides.h"
#include "classes.h"
#include "road_model.hpp"

#include <modstack.h>
#include <notify.h>
#include <polyshp.h>
#include <algorithm>
#include <functional>
#include <unordered_set>

namespace ct {
namespace {
using namespace ct_reference_road;

std::unordered_set<Modifier*> layers;
bool registered = false;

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

struct GuideNode {
    Point3 color;
    std::vector<GuidePath> paths;
    std::vector<GuideLayer> stack;
};

using EmitPath = std::function<void(std::span<const Point3>, bool)>;

GuideNode collect(INode* node, TimeValue t) {
    GuideNode result;
    if (node->IsNodeHidden() || node->IsHidden(GetCOREInterface()->GetHideByCategoryFlags())) return result;
    for (auto* object = node->GetObjOrWSMRef(); object && derived(object->SuperClassID());) {
        auto* stack = static_cast<IDerivedObject*>(object);
        for (int i = 0; i < stack->NumModifiers(); ++i) {
            Modifier* mod = stack->GetModifier(i);
            if (!layers.contains(mod) || !mod->IsEnabled() || !mod->IsEnabledInViews()) continue;
            auto* p = Params(mod);
            if (!p) continue;
            GuideLayer layer{KindOf(mod) == Kind::Road};
            if (layer.isRoad) {
                layer.road.forwardLanes = unsigned(std::clamp(p->GetInt(road::Forward,t),0,32));
                layer.road.backwardLanes = unsigned(std::clamp(p->GetInt(road::Backward,t),0,32));
                layer.road.reverse = p->GetInt(road::Reverse,t) != 0;
                layer.road.width = p->GetFloat(road::LaneWidth,t);
                layer.road.shift = p->GetFloat(road::Shift,t);
            } else {
                layer.cross.left = p->GetInt(cross::Left,t) != 0;
                layer.cross.right = p->GetInt(cross::Right,t) != 0;
            }
            result.stack.push_back(layer);
        }
        object = stack->GetObjRef();
    }
    if (result.stack.empty()) return result;
    std::reverse(result.stack.begin(),result.stack.end());
    Object* obj = node->EvalWorldState(t).obj;
    if (!obj || !obj->IsShapeObject()) return result;
    PolyShape poly;
    static_cast<ShapeObject*>(obj)->MakePolyShape(t,poly,PSHAPE_BUILTIN_STEPS,FALSE);
    const Matrix3 tm = node->GetObjTMAfterWSM(t);
    result.color = node->Selected() ? Point3(1,1,1) : Point3(Color(node->GetWireColor()));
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
        if (path.points.size()>=2) result.paths.push_back(std::move(path));
    }
    return result;
}

// Max clips legacy polylines in place and needs one spare point per batch.
void polyline(GraphicsWindow& gw, std::span<const Point3> points) {
    while (points.size() >= 2) {
        Point3 batch[GW_MAX_VERTS + 1];
        const auto count = std::min<size_t>(points.size(), GW_MAX_VERTS);
        std::copy_n(points.begin(), count, batch);
        gw.polyline(int(count), batch, nullptr, nullptr, FALSE, nullptr);
        points = points.subspan(count - 1);
    }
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

void drawNode(GraphicsWindow& gw, const GuideNode& node, std::span<const Road> roads) {
    gw.setColor(LINE_COLOR,node.color);
    const EmitPath draw = [&](std::span<const Point3> path, bool) { polyline(gw,path); };
    if (node.stack.size()==1) {
        for (const auto& path : node.paths) applyLayer(node.stack.front(),path,roads,draw);
        return;
    }
    // A Road on top of a Road also processes every arrow from the lower layer.
    // Keep the last complete stage if repeatedly multiplying strips exceeds the viewport budget.
    constexpr size_t maxVertices = 250000;
    std::vector<GuidePath> generated;
    std::span<const GuidePath> inputs = node.paths;
    for (const auto& layer : node.stack) {
        std::vector<GuidePath> next;
        size_t used = 0;
        bool overflow = false;
        for (const auto& path : inputs) {
            applyLayer(layer,path,roads,[&](std::span<const Point3> vertices, bool closed) {
                if (overflow || vertices.size()>maxVertices-used) { overflow=true; return; }
                used += vertices.size();
                if (closed) vertices=vertices.first(vertices.size()-1);
                auto& out=next.emplace_back();
                out.closed=closed;
                out.points.reserve(vertices.size());
                for (Point3 v : vertices) out.points.push_back(vec(v));
            });
            if (overflow) break;
        }
        if (overflow) break;
        generated=std::move(next);
        inputs=generated;
    }
    for (const auto& path : inputs) {
        std::vector<Point3> line;
        line.reserve(path.points.size()+size_t(path.closed));
        for (Vec3 v : path.points) line.push_back(point(v));
        if (path.closed && !line.empty()) line.push_back(line.front());
        polyline(gw,line);
    }
}

class GuideDisplay final : public ViewportDisplayCallback {
public:
    BOOL Foreground() override { return TRUE; }
    void GetViewportRect(TimeValue, ViewExp* view, Rect* rect) override {
        rect->SetEmpty();
        if (layers.empty() || !view || !view->IsAlive()) return;
        auto* gw = view->getGW();
        if (gw) *rect = Rect(IPoint2(0,0),IPoint2(gw->getWinSizeX(),gw->getWinSizeY()));
    }
    void Display(TimeValue t, ViewExp* view, int) override {
        if (layers.empty() || !view || !view->IsAlive() || !view->getGW()) return;
        std::unordered_set<INode*> nodes;
        struct Owners final : DependentEnumProc {
            std::unordered_set<INode*>& nodes;
            explicit Owners(std::unordered_set<INode*>& nodes) : nodes(nodes) {}
            int proc(ReferenceMaker* owner) override {
                if (owner->SuperClassID() != BASENODE_CLASS_ID) return DEP_ENUM_CONTINUE;
                nodes.insert(static_cast<INode*>(owner));
                return DEP_ENUM_SKIP;
            }
        };
        for (Modifier* mod : layers) { Owners owners(nodes); mod->DoEnumDependents(&owners); }
        std::vector<GuideNode> geometry;
        for (INode* node : nodes) {
            auto g=collect(node,t);
            if (!g.paths.empty()) geometry.push_back(std::move(g));
        }
        if (geometry.empty()) return;
        // The crossing model reads each authored Road on its source spline, as Trace does.
        std::vector<Road> roads;
        for (const auto& g : geometry)
            for (const auto& layer : g.stack)
                if (layer.isRoad)
                    for (const auto& path : g.paths) roads.push_back(layer.roadOn(path));
        auto& gw = *view->getGW();
        const Matrix3 oldTM = gw.getTransform();
        const DWORD limits = gw.getRndLimits();
        gw.setTransform(Matrix3::Identity);
        gw.setRndLimits(limits & ~(GW_ILLUM | GW_TEXTURE | GW_PICK));
        for (const auto& g : geometry) drawNode(gw,g,roads);
        gw.setRndLimits(limits);
        gw.setTransform(oldTM);
    }
} display;

void onMaxShutdown(void*, NotifyInfo*) {
    if (!registered) return;
    registered = false;
    GetCOREInterface()->UnRegisterViewportDisplayCallback(FALSE, &display);
}
}

void RegisterGuideLayer(Modifier* mod) { layers.insert(mod); }
void UnregisterGuideLayer(Modifier* mod) { layers.erase(mod); }
void InvalidateGuideDisplay() {
    if (registered) GetCOREInterface()->NotifyViewportDisplayCallbackChanged(FALSE, &display);
}
void RegisterGuideDisplay() {
    GetCOREInterface()->RegisterViewportDisplayCallback(FALSE, &display);
    RegisterNotification(onMaxShutdown, nullptr, NOTIFY_SYSTEM_SHUTDOWN);
    registered = true;
}
void UnregisterGuideDisplay() {
    UnRegisterNotification(onMaxShutdown, nullptr, NOTIFY_SYSTEM_SHUTDOWN);
    onMaxShutdown(nullptr, nullptr);
}
}
