#include "driving.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
constexpr double pi = std::numbers::pi_v<double>;
constexpr double levelTolerance = 1.35;
constexpr double standstillGap = 0.85;
constexpr double geometryStep = 12.0;
constexpr double gridSize = 16.0;
constexpr std::uint32_t maxPoints = 1'000'000;

CtPoint operator+(CtPoint a, CtPoint b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
CtPoint operator-(CtPoint a, CtPoint b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
CtPoint operator*(CtPoint p, double s) { return {p.x*s, p.y*s, p.z*s}; }
double dot(CtPoint a, CtPoint b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double crossXY(CtPoint a, CtPoint b) { return a.x*b.y-a.y*b.x; }
double length(CtPoint p) { return std::sqrt(dot(p, p)); }
CtPoint unit(CtPoint p) { const auto n = length(p); return n > 1e-8 ? p*(1/n) : CtPoint{0,1,0}; }
CtPoint horizontal(CtPoint p) { return unit({p.x,p.y,0}); }
CtPoint left(CtPoint p) { p = horizontal(p); return {-p.y,p.x,0}; }
CtPoint mix(CtPoint a, CtPoint b, double t) { return a+(b-a)*t; }
double angle(CtPoint a, CtPoint b) { return std::atan2(crossXY(a,b), a.x*b.x+a.y*b.y); }
CtPoint turn(CtPoint d, double a) {
    return {d.x*std::cos(a)-d.y*std::sin(a), d.x*std::sin(a)+d.y*std::cos(a), d.z};
}

struct Path {
    std::vector<CtPoint> points;
    std::vector<double> distances;
    bool periodic=false;

    void add(CtPoint p) {
        double step = points.empty() ? 0 : length(p-points.back());
        if (!points.empty() && step < .015) return;
        points.push_back(p);
        distances.push_back(distances.empty() ? 0 : distances.back()+step);
    }

    double size() const { return distances.empty() ? 0 : distances.back(); }

    void close() {
        points.back()=points.front();
        const auto previous=points.size()-2;
        distances.back()=distances[previous]+length(points.back()-points[previous]);
        periodic=true;
    }

    double wrap(double s) const {
        if (!periodic || (s>=0 && s<size())) return s;
        s=std::fmod(s,size());
        return s<0 ? s+size() : s;
    }

    double signedGap(double s) const { return periodic ? std::remainder(s,size()) : s; }

    std::size_t segment(double s) const {
        auto it = std::upper_bound(distances.begin(), distances.end(), s);
        return std::clamp<std::size_t>(it-distances.begin(), 1, distances.size()-1)-1;
    }

    CtPoint at(double s) const {
        s = std::clamp(wrap(s), 0.0, size());
        auto i = segment(s);
        return mix(points[i], points[i+1], (s-distances[i])/(distances[i+1]-distances[i]));
    }

    CtPoint direction(double s, double span = .55) const {
        auto a = at(s-span), b = at(s+span);
        return unit(b-a);
    }
};

struct Ref { int path; std::size_t segment; };

template <class T>
class Grid {
    std::unordered_map<std::uint64_t, std::vector<T>> cells;

    static int cell(double c) { return int(std::floor(c/gridSize)); }
    static std::uint64_t key(int x, int y) {
        return (std::uint64_t(std::uint32_t(x)) << 32) | std::uint32_t(y);
    }

public:
    void add(CtPoint a, CtPoint b, T v) {
        for (auto x = cell(std::min(a.x,b.x)); x <= cell(std::max(a.x,b.x)); ++x)
            for (auto y = cell(std::min(a.y,b.y)); y <= cell(std::max(a.y,b.y)); ++y)
                cells[key(x,y)].push_back(v);
    }

    template <class F>
    void visit(CtPoint a, CtPoint b, F&& f) const {
        for (auto x = cell(std::min(a.x,b.x)); x <= cell(std::max(a.x,b.x)); ++x) {
            for (auto y = cell(std::min(a.y,b.y)); y <= cell(std::max(a.y,b.y)); ++y) {
                auto it = cells.find(key(x,y));
                if (it != cells.end()) for (auto v : it->second) f(v);
            }
        }
    }

    void clear() { cells.clear(); }
};

struct Projection {
    double along, separation;
    CtPoint point, direction;
};

Projection project(const Path& path, std::size_t i, CtPoint p) {
    const auto a = path.points[i], b = path.points[i+1], d = b-a;
    const auto xy = d.x*d.x+d.y*d.y;
    const auto u = std::clamp(xy > 1e-10 ? ((p.x-a.x)*d.x+(p.y-a.y)*d.y)/xy : 0.0, 0.0, 1.0);
    const auto q = mix(a,b,u);
    return {std::lerp(path.distances[i],path.distances[i+1],u), length(q-p), q, unit(d)};
}

std::optional<std::pair<double,double>> intersect(CtPoint a, CtPoint b, CtPoint c, CtPoint d) {
    const auto e = b-a, f = d-c, g = c-a;
    const auto determinant = crossXY(e,f);
    if (std::abs(determinant) < 1e-7) return {};
    const auto s = crossXY(g,f)/determinant, t = crossXY(g,e)/determinant;
    if (s < -1e-6 || s > 1.000001 || t < -1e-6 || t > 1.000001) return {};
    if (std::abs(mix(a,b,s).z-mix(c,d,t).z) > levelTolerance) return {};
    return {{std::clamp(s,0.0,1.0),std::clamp(t,0.0,1.0)}};
}

bool insideXY(const Path& ring, CtPoint p) {
    bool inside = false;
    for (std::size_t i=1; i<ring.points.size(); ++i) {
        const auto a=ring.points[i-1], b=ring.points[i];
        if ((a.y > p.y) != (b.y > p.y) && p.x < a.x+(b.x-a.x)*(p.y-a.y)/(b.y-a.y))
            inside = !inside;
    }
    return inside;
}

Path cubic(CtPoint a, CtPoint d, CtPoint in, CtPoint out, double handle) {
    const auto b=a+in*handle, c=d-out*handle;
    Path result;
    const auto count = int(std::clamp(std::ceil((length(a-d)+2*handle)/.45), 8.0, 1000.0));
    for (int i=0; i<=count; ++i) {
        const double t=double(i)/count;
        result.add(mix(mix(mix(a,b,t),mix(b,c,t),t),mix(mix(b,c,t),mix(c,d,t),t),t));
    }
    return result;
}

Path readPath(const CtScene& scene, std::uint32_t first, std::uint32_t count, bool closed,
              std::size_t& total) {
    if (count < 2 || first > scene.pointCount || count > scene.pointCount-first)
        throw std::runtime_error("A road or crossing has fewer than two valid spline samples.");
    Path path;
    path.add(scene.points[first]);
    for (std::uint32_t i=1; i<count+std::uint32_t(closed); ++i) {
        auto a = path.points.back(), b = scene.points[first+i%count];
        const auto steps = std::max(1.0, std::ceil(length(b-a)/geometryStep));
        if (steps > maxPoints-total) throw std::runtime_error("The splines exceed the supported geometry budget.");
        total += std::size_t(steps);
        for (int j=1; j<=int(steps); ++j) path.add(mix(a,b,double(j)/steps));
    }
    if (path.size() < .08) throw std::runtime_error("A road or crossing has no usable length.");
    return path;
}

struct Cut { double begin, end; int junction; };
struct Road { Path path; CtRoad spec; std::vector<Cut> cuts; };
struct Stop { double begin, end, lateral; int control; };
struct Lane {
    Path path;
    int road, travel, strip, from, to;
    double speed, width;
    std::uint32_t classes;
    std::vector<int> exits;
    std::vector<Stop> stops;
};
struct Movement {
    Path path;
    int destination, junction;
    double speed;
    std::vector<Stop> stops;
};
struct Junction {
    std::vector<int> incoming, outgoing;
    std::uint32_t turns;
    double speed;
    bool straightOnly, endpointJoin;
    int loopRoad = -1;
    int occupant = -1;
    int first = -1;
    double since = inf;
    std::size_t queueStep = 0;
};

class Network {
public:
    const CtScene& scene;
    std::vector<Road> roads;
    std::vector<Lane> lanes;
    std::vector<Movement> movements;
    std::vector<Junction> junctions;
    Grid<Ref> laneIndex;
    std::vector<int> speedControls;
    std::size_t lanePoints=0, movementPoints=0;
    int (*progress)(double, void*);
    void* progressContext;

    explicit Network(const CtScene& source, int (*callback)(double, void*), void* context) :
        scene(source), progress(callback), progressContext(context) {
        Grid<Ref> roadIndex;
        std::size_t points=0;
        for (std::uint32_t i=0; i<scene.roadCount; ++i) {
            if (i%64==0) checkpoint();
            const auto spec = scene.roads[i];
            roads.push_back({readPath(scene,spec.firstPoint,spec.pointCount,spec.flags & CT_ROAD_CLOSED,points),spec,{}});
            auto& road=roads.back();
            if (spec.flags & CT_ROAD_CLOSED) road.path.close();
            for (std::size_t j=1; j<road.path.points.size(); ++j)
                roadIndex.add(road.path.points[j-1],road.path.points[j],{int(i),j-1});
        }
        markCrossings(roadIndex,points);
        connectEndpoints(roadIndex);
        // Unmarked roads keep their routes, but real at-grade crossings still need right of way.
        protectCrossings(roadIndex);
        unifyNearbyJunctions();
        buildLanes();
        buildMovements();
        assignControls();
    }

    std::vector<Stop> laneChangeLimits(const Path& path) {
        std::vector<Stop> limits;
        for (auto index:speedControls) {
            const auto& control=scene.controls[index];
            const auto radius=std::hypot(control.length,control.width)*.5+path.size();
            if (length(path.points.front()-control.position)>radius+levelTolerance) continue;
            for (std::size_t i=1;i<path.points.size();++i)
                attach(path,limits,CT_SPEED_LIMIT,control,index,i-1,0);
        }
        sortStops(limits);
        return limits;
    }

private:
    void checkpoint() const {
        if (progress && !progress(0,progressContext)) throw std::runtime_error("Traffic trace canceled.");
    }

    int junction(std::uint32_t turns, double speed, bool straightOnly = false, bool endpointJoin = false) {
        junctions.push_back({{},{},turns,speed,straightOnly,endpointJoin});
        return int(junctions.size()-1);
    }

    bool nearCut(int road, double s, double margin = .15) const {
        for (const auto& cut : roads[road].cuts)
            if (s >= cut.begin-margin && s <= cut.end+margin) return true;
        return false;
    }

    static void cutRoad(Road& road,double begin,double end,int junction) {
        const auto length=road.path.size();
        if (road.path.periodic) {
            if (end-begin>=length) {
                road.cuts.push_back({0,length,junction});
                return;
            }
            if (begin<0) road.cuts.push_back({length+begin,length,junction});
            if (end>length) road.cuts.push_back({0,end-length,junction});
        }
        road.cuts.push_back({std::max(0.0,begin),std::min(length,end),junction});
    }

    void markCrossings(const Grid<Ref>& roadIndex, std::size_t& points) {
        for (std::uint32_t i=0; i<scene.crossCount; ++i) {
            if (i%64==0) checkpoint();
            const auto spec = scene.crosses[i];
            const bool closed = (spec.flags & CT_CROSS_CLOSED) != 0;
            const auto marker = readPath(scene,spec.firstPoint,spec.pointCount,closed,points);
            std::unordered_map<int,std::vector<double>> hits;
            for (std::size_t j=1; j<marker.points.size(); ++j) {
                const auto a=marker.points[j-1], b=marker.points[j];
                roadIndex.visit(a,b,[&](Ref ref) {
                    const auto& path=roads[ref.path].path;
                    if (const auto hit=intersect(path.points[ref.segment],path.points[ref.segment+1],a,b))
                        hits[ref.path].push_back(std::lerp(path.distances[ref.segment],path.distances[ref.segment+1],hit->first));
                });
            }
            // A crossing may straddle a slope. Roads that exceed the marker's height tolerance never enter this group.
            const auto id=junction(spec.flags,spec.speed);
            for (auto& [r,s] : hits) {
                const auto& path=roads[r].path;
                auto& cuts=roads[r].cuts;
                std::sort(s.begin(),s.end());
                s.erase(std::unique(s.begin(),s.end(),[](double a,double b){return b-a < .12;}),s.end());
                if (closed) {
                    s.insert(s.begin(),0);
                    s.push_back(path.size());
                    for (std::size_t k=1; k<s.size(); ++k) {
                        if (s[k]-s[k-1] > .08 && insideXY(marker,path.at((s[k]+s[k-1])*.5)))
                            cuts.push_back({s[k-1],s[k],id});
                    }
                } else {
                    const auto padding = std::max(2.0,std::min(8.0,roads[r].spec.width*1.2));
                    for (auto along : s)
                        cutRoad(roads[r],along-padding,along+padding,id);
                }
            }
        }
    }

    void joinEnd(int r, double end, const Grid<Ref>& roadIndex) {
        if (nearCut(r,end,.45)) return;
        auto& road=roads[r];
        const auto p=road.path.at(end);
        const CtPoint margin{1.15,1.15,0};
        const auto longest=road.path.size();
        auto best=inf;
        int other=-1;
        double at=0;
        roadIndex.visit(p-margin,p+margin,[&](Ref ref) {
            if (ref.path == r) return;
            const auto& path=roads[ref.path].path;
            const auto q=project(path,ref.segment,p);
            if (q.separation > 1.15 || std::abs(q.point.z-p.z) > levelTolerance) return;
            if (q.separation < best) { best=q.separation; other=ref.path; at=q.along; }
        });
        if (other < 0) return;
        auto& target=roads[other];
        const auto a=std::max(0.0,end-1.6), b=std::min(longest,end+1.6);
        for (const auto& cut : target.cuts) {
            if (at >= cut.begin-.65 && at <= cut.end+.65) {
                road.cuts.push_back({a,b,cut.junction});
                junctions[cut.junction].loopRoad=-1;
                return;
            }
        }
        const auto id=junction(CT_TURN_LEFT|CT_TURN_RIGHT,std::min(road.spec.speed,target.spec.speed),false,true);
        road.cuts.push_back({a,b,id});
        cutRoad(target,at-1.6,at+1.6,id);
    }

    void connectEndpoints(const Grid<Ref>& roadIndex) {
        for (int i=0; i<int(roads.size()); ++i) {
            if (i%64==0) checkpoint();
            auto& road=roads[i];
            if (road.path.periodic) continue;
            if (length(road.path.points.front()-road.path.points.back()) < .3 &&
                !nearCut(i,0) && !nearCut(i,road.path.size())) {
                const auto id=junction(CT_TURN_LEFT|CT_TURN_RIGHT,road.spec.speed);
                junctions[id].loopRoad=i;
                const auto pad=std::min(3.0,road.path.size()*.15);
                road.cuts.push_back({0,pad,id});
                road.cuts.push_back({road.path.size()-pad,road.path.size(),id});
            }
            joinEnd(i,0,roadIndex);
            joinEnd(i,road.path.size(),roadIndex);
        }
    }

    void protectCrossings(const Grid<Ref>& roadIndex) {
        for (int r=0; r<int(roads.size()); ++r) {
            if (r%64==0) checkpoint();
            auto& road=roads[r];
            for (std::size_t j=1; j<road.path.points.size(); ++j) {
                const auto a=road.path.points[j-1], b=road.path.points[j];
                roadIndex.visit(a,b,[&](Ref ref) {
                    if (ref.path >= r) return;
                    auto& other=roads[ref.path];
                    if (const auto hit=intersect(a,b,other.path.points[ref.segment],other.path.points[ref.segment+1])) {
                        const auto s=std::lerp(road.path.distances[j-1],road.path.distances[j],hit->first);
                        const auto t=std::lerp(other.path.distances[ref.segment],other.path.distances[ref.segment+1],hit->second);
                        if (nearCut(r,s,.7) || nearCut(ref.path,t,.7)) return;
                        const auto id=junction(0,std::min({11.0, road.spec.speed,other.spec.speed}),true);
                        const auto pad=std::clamp((road.spec.width+other.spec.width)*.8,2.0,7.0);
                        cutRoad(road,s-pad,s+pad,id);
                        cutRoad(other,t-pad,t+pad,id);
                    }
                });
            }
        }
    }

    void unifyNearbyJunctions() {
        std::vector<int> groups(junctions.size());
        for (int i=0; i<int(groups.size()); ++i) groups[i]=i;
        auto root=[&](int i) {
            while (groups[i]!=i) { groups[i]=groups[groups[i]]; i=groups[i]; }
            return i;
        };
        auto unite=[&](int x,int y) {
            auto a=root(x), b=root(y);
            if (a==b) return;
            if (a>b) std::swap(a,b);
            groups[b]=a;
            junctions[a].turns&=junctions[b].turns;
            junctions[a].speed=std::min(junctions[a].speed,junctions[b].speed);
            junctions[a].straightOnly|=junctions[b].straightOnly;
            junctions[a].endpointJoin&=junctions[b].endpointJoin;
            if (junctions[a].loopRoad!=junctions[b].loopRoad) junctions[a].loopRoad=-1;
        };
        for (auto& road : roads) {
            auto& cuts=road.cuts;
            std::sort(cuts.begin(),cuts.end(),[](const Cut& a,const Cut& b){return a.begin<b.begin;});
            double trailing=-inf;
            int previous=-1;
            for (const auto& cut : cuts) {
                if (cut.begin<=trailing+.15) unite(previous,cut.junction);
                if (cut.end>trailing) { trailing=cut.end; previous=cut.junction; }
            }
            if (road.path.periodic && !cuts.empty() && cuts.front().begin+road.path.size()<=trailing+.15)
                unite(previous,cuts.front().junction);
        }
        for (auto& road : roads) for (auto& cut : road.cuts) cut.junction=root(cut.junction);
    }

    void span(int index, double a, double b, int from, int to) {
        if (b-a < .15) return;
        const auto& road=roads[index];
        const auto& spec=road.spec;
        const auto reverse=(spec.flags & CT_ROAD_REVERSE)!=0;
        const int n=int(spec.forwardLanes+spec.backwardLanes);
        for (int i=0; i<n; ++i) {
            const int strip=int(spec.forwardLanes)-1-i;
            const int travel=ct_lane::direction(strip,reverse);
            const auto shift=ct_lane::offset(spec.shift,spec.width,strip+.5,reverse);
            auto offset=[&](double u) { return road.path.at(u)-left(road.path.direction(u))*shift; };
            Lane lane{{},index,travel,i,travel>0 ? from : to,travel>0 ? to : from,spec.speed,spec.width,spec.classes,{},{}};
            const auto append=[&](double low,double high) {
                if (high<=low) return;
                lane.path.add(offset(low));
                const auto begin=std::upper_bound(road.path.distances.begin(),road.path.distances.end(),low+.015);
                const auto end=std::lower_bound(road.path.distances.begin(),road.path.distances.end(),high-.015);
                for (auto it=begin; it<end; ++it) lane.path.add(offset(*it));
                lane.path.add(offset(high));
            };
            append(a,std::min(b,road.path.size()));
            if (b>road.path.size()) append(0,b-road.path.size());
            if (lane.path.size() < .08) continue;
            if (travel < 0) {
                Path reversed;
                for (auto it=lane.path.points.rbegin(); it!=lane.path.points.rend(); ++it) reversed.add(*it);
                lane.path=std::move(reversed);
            }
            if (road.path.periodic && from<0 && to<0) lane.path.close();
            if (lane.path.size()<.08) continue;
            const int id=int(lanes.size());
            lanePoints+=lane.path.points.size();
            if (lanes.size() >= 100'000 || lanePoints>3'000'000)
                throw std::runtime_error("The road network has too many lane sections or samples.");
            if (lane.from >= 0) junctions[lane.from].outgoing.push_back(id);
            if (lane.to >= 0) junctions[lane.to].incoming.push_back(id);
            for (std::size_t j=1; j<lane.path.points.size(); ++j)
                laneIndex.add(lane.path.points[j-1],lane.path.points[j],{id,j-1});
            lanes.push_back(std::move(lane));
        }
    }

    void buildLanes() {
        for (int i=0; i<int(roads.size()); ++i) {
            if (i%64==0) checkpoint();
            auto& road=roads[i];
            auto& cuts=road.cuts;
            const auto wrap=road.path.periodic && !cuts.empty();
            int last=-1;
            double s=0;
            for (const auto& cut : cuts) {
                if (cut.end <= s+.05) continue;
                if (cut.begin > s+.15 && (!wrap || last>=0)) span(i,s,cut.begin,last,cut.junction);
                s=cut.end;
                last=cut.junction;
            }
            if (wrap) span(i,s,road.path.size()+cuts.front().begin,last,cuts.front().junction);
            else span(i,s,road.path.size(),last,-1);
        }
        if (lanes.empty()) throw std::runtime_error("The splines have no drivable lane sections.");
    }

    void buildMovements() {
        for (int j=0; j<int(junctions.size()); ++j) {
            if (j%64==0) checkpoint();
            auto& node=junctions[j];
            for (int a : node.incoming) {
                auto& lane=lanes[a];
                for (int b : node.outgoing) {
                    if (a == b && lane.path.size() < 3) continue;
                    const auto& target=lanes[b];
                    if (!(lane.classes & target.classes)) continue;
                    const auto sourceDir=lane.path.direction(lane.path.size()), targetDir=target.path.direction(0);
                    const auto delta=angle(sourceDir,targetDir);
                    const bool straight=std::abs(delta) < .30;
                    const bool continuation=lane.road == target.road && lane.travel == target.travel;
                    if (node.straightOnly && !continuation) continue;
                    if (!continuation && (std::abs(delta) > 2.6 || (delta>.30 && !(node.turns & CT_TURN_LEFT)) ||
                        (delta<-.30 && !(node.turns & CT_TURN_RIGHT)))) continue;
                    if (continuation && lane.strip != target.strip && straight) continue;
                    const auto source=lane.path.points.back(), dest=target.path.points.front();
                    const auto chord=length(dest-source);
                    if (chord < .075 || chord > 150 || std::abs(dest.z-source.z) > 1.8+chord*.20) continue;
                    if (dot(dest-source,sourceDir) < -chord*.38 || dot(dest-source,targetDir) < -chord*.38) continue;
                    const auto handle=chord*(straight ? .29 : .45);
                    const int movement=int(movements.size());
                    if (movements.size() >= 400'000) throw std::runtime_error("The crossings have too many lane connections.");
                    auto path=cubic(source,dest,sourceDir,targetDir,handle);
                    movementPoints+=path.points.size();
                    if (movementPoints>3'000'000) throw std::runtime_error("The crossings have too many turn samples.");
                    movements.push_back({std::move(path),b,j,
                        std::min({lane.speed,target.speed,node.speed}),{}});
                    lane.exits.push_back(movement);
                }
            }
        }
    }

    static bool clip(double origin, double step, double half, double& low, double& high) {
        if (std::abs(step) < 1e-8) return std::abs(origin)<=half;
        auto a=(-half-origin)/step, b=(half-origin)/step;
        if (a>b) std::swap(a,b);
        low=std::max(low,a);
        high=std::min(high,b);
        return low<high;
    }

    void attach(const Path& path, std::vector<Stop>& stops, int kind, const CtControl& h, int index,
                std::size_t i, double laneWidth) {
        const auto f=horizontal(h.forward)*((h.flags&CT_REVERSE_CONTROL) ? -1.0 : 1.0);
        const auto l=left(f);
        const auto a=path.points[i]-h.position, d=path.points[i+1]-path.points[i];
        const auto alignment=dot(horizontal(d),f);
        const bool station=kind==CT_BUS_STOP || kind==CT_PARKING;
        if (kind==CT_BUS_STOP && alignment < .35) return;
        if ((kind==CT_STOP_LINE || kind==CT_SIGNAL) && alignment < -.35) return;
        double low=0, high=1;
        const auto widen = station ? laneWidth+1.5 : kind==CT_OBSTACLE ? laneWidth*.24 : 0.0;
        if (!clip(dot(a,f),dot(d,f),h.length*.5,low,high) ||
            !clip(dot(a,l),dot(d,l),h.width*.5+widen,low,high) ||
            !clip(a.z,d.z,levelTolerance,low,high)) return;
        const auto closest=project(path,i,h.position);
        stops.push_back({std::lerp(path.distances[i],path.distances[i+1],low),
                         std::lerp(path.distances[i],path.distances[i+1],high),closest.separation,index});
    }

    static void sortStops(std::vector<Stop>& stops) {
        std::sort(stops.begin(),stops.end(),[](const Stop& a,const Stop& b) {
            return a.control==b.control ? a.begin<b.begin : a.control<b.control;
        });
        std::vector<Stop> combined;
        for (const auto& stop : stops) {
            if (!combined.empty() && combined.back().control==stop.control && stop.begin<=combined.back().end+.05) {
                combined.back().end=std::max(combined.back().end,stop.end);
                combined.back().lateral=std::min(combined.back().lateral,stop.lateral);
            } else combined.push_back(stop);
        }
        std::sort(combined.begin(),combined.end(),[](const Stop& a,const Stop& b) {
            return a.begin==b.begin ? a.control<b.control : a.begin<b.begin;
        });
        stops=std::move(combined);
    }

    void assignControls() {
        Grid<Ref> turnIndex;
        for (int m=0; m<int(movements.size()); ++m) {
            if (m%500==0) checkpoint();
            const auto& path=movements[m].path;
            for (std::size_t i=1; i<path.points.size(); ++i)
                turnIndex.add(path.points[i-1],path.points[i],{m,i-1});
        }
        for (std::uint32_t i=0; i<scene.controlCount; ++i) {
            if (i%64==0) checkpoint();
            const auto& h=scene.controls[i];
            if (h.kind==CT_SPEED_LIMIT) speedControls.push_back(int(i));
            const auto r=std::hypot(h.length,h.width)*.5+17;
            const CtPoint margin{r,r,0};
            laneIndex.visit(h.position-margin,h.position+margin,[&](Ref ref) {
                auto& lane=lanes[ref.path];
                attach(lane.path,lane.stops,int(h.kind),h,int(i),ref.segment,lane.width);
            });
            if (h.kind!=CT_BUS_STOP && h.kind!=CT_PARKING)
                turnIndex.visit(h.position-margin,h.position+margin,[&](Ref ref){
                    auto& move=movements[ref.path];
                    attach(move.path,move.stops,int(h.kind),h,int(i),ref.segment,lanes[move.destination].width);
                });
        }
        for (auto& lane : lanes) {
            sortStops(lane.stops);
            if (!lane.path.periodic || lane.stops.empty()) continue;
            // Copies on either side keep helper intervals continuous through the authored seam.
            const auto period=lane.path.size();
            const auto count=lane.stops.size();
            lane.stops.reserve(count*3);
            for (std::size_t i=0;i<count;++i) {
                const auto stop=lane.stops[i];
                lane.stops.push_back({stop.begin-period,stop.end-period,stop.lateral,stop.control});
                lane.stops.push_back({stop.begin+period,stop.end+period,stop.lateral,stop.control});
            }
            sortStops(lane.stops);
        }
        for (auto& move : movements) sortStops(move.stops);
    }
};

struct Vehicle {
    CtVehicle spec;
    int lane=-1, movement=-1, route=-2;
    int heldJunction=-1, heldControl=-1;
    double along=0, speed=0, distance=0, joinedAt=0, throttle=0;
    double waitSince=inf, dwellUntil=-inf;
    double nextLaneCheck=-inf, nextPass=-inf;
    bool waitingForMerge=false;
    std::unordered_map<int,double> served;
    std::uint32_t state=CT_WAITING;
    std::uint32_t decisions=0;
    struct Detour {
        enum Phase { entering, parked, leaving, changing };
        Path path, exit;
        int destination;
        double rejoin;
        Phase phase;
        std::vector<Stop> limits;
        CtPoint parkedForward{};
    };
    std::optional<Detour> detour;
};

struct Position { CtPoint point, direction; };

bool overlaps(const Vehicle& a,const Position& p,const Vehicle& b,const Position& q,double margin=.09) {
    if (p.point.z+a.spec.height+.15 < q.point.z || q.point.z+b.spec.height+.15 < p.point.z) return false;
    const auto displacement=q.point-p.point;
    const auto af=horizontal(p.direction), al=left(af), bf=horizontal(q.direction), bl=left(bf);
    for (auto axis : {af,al,bf,bl}) {
        const auto radius=(std::abs(dot(af,axis))*a.spec.length+std::abs(dot(al,axis))*a.spec.width+
                           std::abs(dot(bf,axis))*b.spec.length+std::abs(dot(bl,axis))*b.spec.width)*.5+margin;
        if (std::abs(dot(displacement,axis))>=radius) return false;
    }
    return true;
}

std::uint32_t scramble(std::uint32_t value) {
    value=(value^(value>>16))*0x7feb352d;
    value=(value^(value>>15))*0x846ca68b;
    return value^(value>>16);
}

class Traffic {
    Network network;
    const CtScene& scene;
    std::vector<Vehicle> cars;
    std::vector<Position> positions;
    std::vector<int> stationOccupants;
    std::vector<std::vector<int>> laneOccupants, turnOccupants;
    std::vector<int> order, usedLanes, usedMovements;
    Grid<int> trafficIndex;
    double largestRadius=0;
    double now;
    std::uint32_t nextSample=1;
    std::size_t queueStep=0;

    const Path& path(const Vehicle& v) const {
        if (v.detour) return v.detour->path;
        if (v.movement>=0) return network.movements[v.movement].path;
        return network.lanes[v.lane].path;
    }

    Position at(const Path& p, double distance) const { return {p.at(distance),p.direction(distance)}; }
    Position at(const Vehicle& v) const {
        if (v.detour && v.detour->phase==Vehicle::Detour::parked && v.state==CT_PARKED)
            return {v.detour->path.points.back(),v.detour->parkedForward};
        return at(path(v),v.along);
    }

    const std::vector<Stop>& stops(const Vehicle& v) const {
        if (v.detour) return v.detour->limits;
        if (v.movement>=0) return network.movements[v.movement].stops;
        return network.lanes[v.lane].stops;
    }

    bool green(const CtControl& h) const {
        if (h.flags&CT_ANIMATED_SIGNAL) {
            if (nextSample>=scene.timeCount) return scene.signalValues[h.firstSignalValue+scene.timeCount-1] > 50;
            const auto before=nextSample-1;
            const auto f=(now-scene.times[before])/(scene.times[nextSample]-scene.times[before]);
            return std::lerp(scene.signalValues[h.firstSignalValue+before],
                scene.signalValues[h.firstSignalValue+nextSample],std::clamp(f,0.0,1.0))>50;
        }
        auto phase=std::fmod(now,h.period)/h.period;
        if (phase<0) phase+=1;
        const auto slot=std::min(23,int(std::floor(phase*24+1e-10)));
        return (h.greenMask & (1u<<slot))!=0;
    }

    bool live(int id,const Position& p,double margin=.09,double later=0) const {
        bool free=true;
        const auto& v=cars[id];
        const auto r=largestRadius+std::hypot(v.spec.length,v.spec.width)*.5+margin+.2;
        const CtPoint d{r,r,0};
        trafficIndex.visit(p.point-d,p.point+d,[&](int other) {
            if (!free || other==id) return;
            const auto& w=cars[other];
            auto view=positions[other];
            // A leader can move away as the car pulls out. Actual steps still check live positions.
            if (later>0 && !w.detour && w.movement<0 && w.lane==v.lane) {
                const auto& lane=network.lanes[w.lane].path;
                if (lane.signedGap(w.along-v.along)>0) view=at(lane,w.along+w.speed*later);
            }
            if (overlaps(v,p,w,view,margin)) free=false;
        });
        return free;
    }

    bool clearAlong(int id,int lane,double s,double extra=0) const {
        const auto length=cars[id].spec.length;
        for (auto other:laneOccupants[lane]) {
            const auto& w=cars[other];
            if (other==id || (w.detour ? !mergingInto(w,lane) : w.lane!=lane || w.movement>=0)) continue;
            const auto along=w.detour ? w.detour->rejoin : w.along;
            const auto sep=(length+w.spec.length)*.5+standstillGap;
            const auto gap=network.lanes[lane].path.signedGap(along-s);
            if (gap>=-sep && gap<=sep+extra) return false;
        }
        return true;
    }

    static bool mergingInto(const Vehicle& v,int lane) {
        return v.detour && v.detour->phase==Vehicle::Detour::changing && v.detour->destination==lane;
    }

    bool served(const Vehicle& v,int stop) const {
        auto last=v.served.find(stop);
        return last!=v.served.end() && v.distance-last->second<std::max(16.0,scene.controls[stop].length*1.6);
    }

    void remember(Vehicle& v,int control) { v.served[control]=v.distance; }

    static bool hasExitSpace(const Vehicle& v,const Lane& lane) {
        return lane.path.size()>=v.spec.length+.65;
    }

    bool usableExit(const Vehicle& v,int id) const {
        const auto& move=network.movements[id];
        const auto& dest=network.lanes[move.destination];
        if (!fits(v,dest) || !hasExitSpace(v,dest) || move.speed<=0) return false;
        const auto obstacle=[&](const Stop& marker) { return scene.controls[marker.control].kind==CT_OBSTACLE; };
        return std::none_of(move.stops.begin(),move.stops.end(),obstacle) &&
            std::none_of(dest.stops.begin(),dest.stops.end(),[&](const Stop& marker) {
                return marker.begin<v.spec.length+2 && obstacle(marker);
            });
    }

    bool continuesLane(const Vehicle& v,int id) const {
        if (!usableExit(v,id)) return false;
        const auto& move=network.movements[id];
        if (!network.junctions[move.junction].endpointJoin) return true;
        const auto& source=network.lanes[v.lane];
        const auto& target=network.lanes[move.destination];
        const auto heading=horizontal(source.path.direction(source.path.size()));
        const auto offset=target.path.points.front()-source.path.points.back();
        // A junction inferred from coincident spline ends can encode a lateral merge right at the cut.
        return dot(heading,horizontal(target.path.direction(0)))<.96 ||
            std::abs(dot(offset,left(heading)))<.6*(source.width+target.width)*.5;
    }

    int route(int i) {
        auto& v=cars[i];
        const auto& lane=network.lanes[v.lane];
        int best=-1;
        double priority=-inf;
        const double half=v.spec.length*.5;
        for (int id : lane.exits) {
            if (!usableExit(v,id)) continue;
            const auto& move=network.movements[id];
            const auto& dest=network.lanes[move.destination];
            const auto direction=dest.path.direction(0), source=lane.path.direction(lane.path.size());
            const auto deflection=std::abs(angle(source,direction));
            const auto h=scramble(scene.seed ^ scramble(std::uint32_t(i)+1) ^ scramble(v.decisions+1) ^ scramble(std::uint32_t(id)+1));
            const double variability=double(h)/double(std::numeric_limits<std::uint32_t>::max());
            double score=variability+std::cos(deflection)*.40;
            if (dest.exits.empty() && lane.exits.size()>1) score-=.35;
            if (!clearAlong(i,move.destination,half+.15,half)) score-=.30;
            if (v.spec.vehicleClass!=CT_CAR) {
                const auto& road=network.roads[dest.road].spec;
                const auto outer=dest.strip<int(road.forwardLanes) ? 0 : int(road.forwardLanes+road.backwardLanes)-1;
                const bool onRight=dest.strip==outer;
                score+=onRight ? .32 : 0;
            }
            if (score>priority) { priority=score; best=id; }
        }
        return best;
    }

    void populate() {
        ++queueStep;
        trafficIndex.clear();
        order.clear();
        for (auto lane : usedLanes) laneOccupants[lane].clear();
        for (auto movement : usedMovements) turnOccupants[movement].clear();
        usedLanes.clear();
        usedMovements.clear();
        for (int i=0; i<int(cars.size()); ++i) {
            auto& v=cars[i];
            if (v.heldJunction>=0 && ((!v.detour && v.movement<0 && v.along-v.joinedAt>v.spec.length*.5+.35) || v.detour)) {
                network.junctions[v.heldJunction].occupant=-1;
                v.heldJunction=-1;
            }
            const auto p=positions[i].point;
            trafficIndex.add(p,p,i);
            if (!v.detour || v.detour->phase==Vehicle::Detour::changing) registerVehicle(i);
            order.push_back(i);
        }
        std::sort(order.begin(),order.end(),[&](int a,int b) {
            const auto& x=cars[a]; const auto& y=cars[b];
            auto key=[](const Vehicle& v){ return v.detour ? 0 : v.movement>=0 ? 1 : 2; };
            if (key(x)!=key(y)) return key(x)<key(y);
            if (x.along!=y.along) return x.along>y.along;
            return a<b;
        });
        for (auto id : order) reserve(id);
    }

    void registerVehicle(int id) {
        const auto& v=cars[id];
        const bool onTurn=v.movement>=0;
        const auto segment=v.detour ? v.detour->destination : onTurn ? v.movement : v.lane;
        auto& occupants=onTurn ? turnOccupants[segment] : laneOccupants[segment];
        if (occupants.empty()) (onTurn ? usedMovements : usedLanes).push_back(segment);
        occupants.push_back(id);
    }

    bool clearExit(int id,const Movement& move) const {
        const auto& v=cars[id];
        if (!hasExitSpace(v,network.lanes[move.destination])) return false;
        return clearAlong(id,move.destination,v.spec.length*.5+.35,v.spec.length*.5+standstillGap);
    }

    struct Gate { int stop=-1; bool red=false; };
    Gate checkGate(const Vehicle& v,const Movement& move) const {
        Gate result;
        auto consider=[&](const Stop& marker) {
            const auto& control=scene.controls[marker.control];
            if (control.kind==CT_SIGNAL && !green(control)) result.red=true;
            if (control.kind==CT_STOP_LINE && !served(v,marker.control)) result.stop=marker.control;
        };
        for (const auto& marker : move.stops) consider(marker);
        for (const auto& marker : network.lanes[move.destination].stops) {
            if (marker.begin>v.spec.length+.95) break;
            consider(marker);
        }
        return result;
    }

    void reserve(int id) {
        auto& v=cars[id];
        if (v.detour || v.movement>=0 || v.dwellUntil>now || !v.spec.speed ||
            (!v.speed && !v.spec.acceleration)) return;
        const auto& lane=network.lanes[v.lane];
        if (lane.path.periodic) return;
        const auto gap=lane.path.size()-v.along;
        if (gap>std::max(4.0,v.spec.length*.5+1)) return;
        if (v.route==-2) v.route=route(id);
        if (v.route<0) return;
        const auto& move=network.movements[v.route];
        auto& node=network.junctions[move.junction];
        const auto gate=checkGate(v,move);
        // Eligibility comes before the queue. A red approach never blocks green traffic.
        if (gate.red || gate.stop>=0 || !clearExit(id,move)) return;
        if (gap>v.spec.length*.5+.65) return;
        for (const auto& marker : lane.stops) {
            const auto before=std::max(0.0,marker.begin-v.spec.length*.5-.25);
            if (before+.12<v.along) continue;
            const auto& control=scene.controls[marker.control];
            if ((control.kind==CT_SIGNAL && !green(control)) ||
                (control.kind==CT_STOP_LINE && !served(v,marker.control)) ||
                control.kind==CT_OBSTACLE) return;
        }
        if (!std::isfinite(v.waitSince)) v.waitSince=now;
        if (node.queueStep!=queueStep) {
            node.queueStep=queueStep;
            node.first=-1;
            node.since=inf;
        }
        if (v.waitSince<node.since || (v.waitSince==node.since && id<node.first)) {
            node.first=id;
            node.since=v.waitSince;
        }
    }

    double truckTurnLimit(const Vehicle& v,const Path& path,double station) const {
        const double half=std::clamp(v.spec.wheelbase*.5,1.,4.);
        // Look half an axle spacing ahead on the current lane.
        station+=half;
        if (!path.periodic && (station<2*half || station+2*half>path.size())) return inf;
        const auto first=path.at(station-2*half),before=path.at(station-half),center=path.at(station);
        const auto after=path.at(station+half),last=path.at(station+2*half);
        const auto entryTurn=angle(before-first,center-before),exitTurn=angle(after-center,last-after);
        // Isolated spline corners are handled by the ordinary corner and junction rules.
        // On a sustained turn the truck has to steer continuously through the entire wheelbase.
        if (entryTurn*exitTurn<=0 || std::min(std::abs(entryTurn),std::abs(exitTurn))<.003) return inf;
        auto a=center-first,b=last-center,c=last-first;
        a.z=b.z=c.z=0;
        const double twiceArea=2*std::abs(crossXY(a,b));
        if (twiceArea<1e-8) return inf;
        const double radius=length(a)*length(b)*length(c)/twiceArea;
        const double steer=std::atan2(v.spec.wheelbase,radius);
        // Flat-circle tests lose speed progressively between about 12 and 18
        // degrees of steering. Broad curves approach seven degrees of yaw per second.
        const double reserve=std::clamp((17.7*pi/180-steer)/(5.75*pi/180),0.,1.);
        const auto geometricLimit=std::max(.06,6.85*pi/180*radius*reserve);
        // The original still responds to a low Maneuver setting on broad arcs:
        // at 1 km/h the measured truck travelled about 0.65 m/s.
        return std::min(geometricLimit,2.3*v.spec.maneuverability);
    }

    double curveSpeed(const Vehicle& v,const Path& p,double s) const {
        double result=inf;
        const bool truckFollowingLane=v.spec.vehicleClass==CT_TRUCK && v.movement<0 && !v.detour;
        const auto window=std::clamp(v.speed*.40+1.5,2.0,10.0);
        for (double n=0; n<=window; n+=2.0) {
            const auto a=p.periodic ? s+n-1.10 : std::max(0.0,s+n-1.10);
            const auto b=p.periodic ? s+n+1.10 : std::min(p.size(),s+n+1.10);
            if (b-a<.25) continue;
            const auto bend=std::abs(angle(p.direction(a),p.direction(b)));
            if (bend>.035) {
                const auto radius=(b-a)/bend;
                const double turning=truckFollowingLane ? truckTurnLimit(v,p,s+n) : inf;
                const auto corner=std::min(std::isfinite(turning) ? turning : v.spec.maneuverability,
                                           std::sqrt(radius*2.35));
                result=std::min(result,std::sqrt(corner*corner+2*3.1*n));
            }
        }
        return result;
    }

    bool safeArea(int id,const Path& p,double seconds=0) const {
        for (double s=.35; s<p.size(); s+=1.25)
            if (!live(id,at(p,s),.16,s/p.size()*seconds)) return false;
        return live(id,at(p,p.size()),.16,seconds);
    }

    bool obstacleAt(const Vehicle& v, const Path& p, double s) const {
        const auto vehicle=at(p,s);
        for (std::uint32_t i=0;i<scene.controlCount;++i) {
            const auto& obstacle=scene.controls[i];
            if (obstacle.kind!=CT_OBSTACLE || std::abs(vehicle.point.z-obstacle.position.z)>levelTolerance) continue;
            const auto delta=vehicle.point-obstacle.position;
            const auto beam=std::hypot(v.spec.width,v.spec.length)*.5;
            if (std::abs(dot(delta,horizontal(obstacle.forward)))>obstacle.length*.5+beam ||
                std::abs(dot(delta,left(obstacle.forward)))>obstacle.width*.5+beam) continue;
            const auto f=horizontal(obstacle.forward), l=left(f), vf=horizontal(vehicle.direction), vl=left(vf);
            bool separated=false;
            for (auto axis : {f,l,vf,vl}) {
                const auto extent=(std::abs(dot(f,axis))*obstacle.length+std::abs(dot(l,axis))*obstacle.width+
                                   std::abs(dot(vf,axis))*v.spec.length+std::abs(dot(vl,axis))*v.spec.width)*.5;
                if (std::abs(dot(delta,axis))>=extent) { separated=true; break; }
            }
            if (!separated) return true;
        }
        return false;
    }

    bool clearDetour(int id,const Path& p,double seconds=0) const {
        if (!safeArea(id,p,seconds)) return false;
        for (double s=.35;s<p.size();s+=.6) if (obstacleAt(cars[id],p,s)) return false;
        return !obstacleAt(cars[id],p,p.size());
    }

    double laneChangeReach(const Vehicle& v) const {
        return std::max(minimumLaneChange(v),std::min(5.5+v.speed*.80,24.0));
    }

    static double minimumLaneChange(const Vehicle& v) { return std::max(5.5,v.spec.length*.80); }

    bool clearToMerge(int id,int lane,double begin,double end,double seconds,double speed) const {
        const auto& v=cars[id];
        const auto& target=network.lanes[lane].path;
        for (auto other:laneOccupants[lane]) {
            const auto& w=cars[other];
            if (other==id || (w.detour ? !mergingInto(w,lane) : w.lane!=lane || w.movement>=0)) continue;
            const auto separation=(v.spec.length+w.spec.length)*.5+standstillGap;
            const auto comfortable=[&](double gap) {
                // Give the closing vehicle time to react and room to match the slower vehicle's speed.
                const auto faster=gap>=0 ? speed : w.speed, slower=gap>=0 ? w.speed : speed;
                const auto extra=faster>slower ? .65*(faster-slower)+(faster*faster-slower*slower)/8.0 : 0;
                return std::abs(gap)>=separation+extra;
            };
            if (w.detour) {
                if (!comfortable(target.signedGap(w.detour->rejoin-end))) return false;
            } else {
                const auto atMiddle=target.signedGap(w.along+w.speed*seconds*.5-(begin+end)*.5);
                const auto atEnd=target.signedGap(w.along+w.speed*seconds-end);
                if (atMiddle*atEnd<=0 || !comfortable(atMiddle) || !comfortable(atEnd)) return false;
            }
        }
        return true;
    }

    bool blocksLaneChange(const Lane& lane,double start,double end,bool destination) const {
        return std::any_of(lane.stops.begin(),lane.stops.end(),[&](const Stop& stop) {
            const auto kind=scene.controls[stop.control].kind;
            return stop.begin<end && stop.end>start &&
                (kind==CT_SIGNAL || kind==CT_STOP_LINE || (destination && kind==CT_OBSTACLE));
        });
    }

    bool changeLane(int id,bool ending,bool waitForGap,double fasterThan) {
        auto& v=cars[id];
        const auto& source=network.lanes[v.lane];
        const auto here=positions[id];
        const auto remaining=source.path.periodic ? inf : source.path.size()-v.along;
        const auto half=v.spec.length*.5;
        const auto reach=std::min(laneChangeReach(v),remaining-half-.6);
        if (reach<minimumLaneChange(v) ||
            blocksLaneChange(source,v.along-half,v.along+reach+half,false)) return false;
        const auto searchRadius=(source.width+20)*.5+.25;
        const CtPoint margin{searchRadius,searchRadius,0};
        const auto heading=horizontal(here.direction);
        auto best=inf;
        std::optional<Vehicle::Detour> replacement;
        network.laneIndex.visit(here.point-margin,here.point+margin,[&](Ref ref) {
            if (ref.path==v.lane) return;
            const auto& target=network.lanes[ref.path];
            const auto targetSpeed=std::min(v.spec.speed,target.speed);
            if (!fits(v,target) || targetSpeed<=std::max(0.0,fasterThan)) return;
            const auto q=project(target.path,ref.segment,here.point);
            const auto spacing=(source.width+target.width)*.5;
            const auto lateral=std::abs(dot(q.point-here.point,left(heading)));
            if (q.separation>=best || lateral<spacing*.60 || lateral>spacing+.25 ||
                std::abs(q.point.z-here.point.z)>.65 || dot(heading,horizontal(q.direction))<.96 ||
                std::abs(dot(q.point-here.point,heading))>1.0) return;
            const auto end=q.along+reach;
            const auto tailroom=target.path.size()-(target.path.periodic ? reach : end);
            if (tailroom<half+1 || blocksLaneChange(target,q.along-half,end+v.spec.length,true)) return;
            if (ending && !target.path.periodic && target.path.size()-q.along<remaining+std::max(v.spec.length,6.0) &&
                std::none_of(target.exits.begin(),target.exits.end(),[&](int turn){ return usableExit(v,turn); })) return;
            const auto finish=at(target.path,end);
            const auto parallel=at(source.path,v.along+reach);
            if (dot(horizontal(parallel.direction),horizontal(finish.direction))<.90 ||
                std::abs(parallel.point.z-finish.point.z)>.65 || length(parallel.point-finish.point)>spacing+2.0) return;
            const auto seconds=reach/std::max(2.5,std::min(v.spec.maneuverability,v.speed+v.spec.acceleration));
            const auto mergeSpeed=std::min({targetSpeed,v.spec.maneuverability,v.speed+v.spec.acceleration*seconds});
            if (!clearToMerge(id,ref.path,q.along,end,seconds,mergeSpeed)) {
                if (waitForGap) v.waitingForMerge=true;
                return;
            }
            auto maneuver=cubic(here.point,finish.point,here.direction,finish.direction,reach*.34);
            if (!clearDetour(id,maneuver,seconds*.8)) {
                if (waitForGap) v.waitingForMerge=true;
                return;
            }
            best=q.separation;
            replacement=Vehicle::Detour{std::move(maneuver),{},ref.path,target.path.wrap(end),Vehicle::Detour::changing};
        });
        if (!replacement) return false;
        replacement->limits=network.laneChangeLimits(replacement->path);
        v.detour=std::move(replacement);
        v.along=0;
        v.waitingForMerge=false;
        registerVehicle(id);
        return true;
    }

    bool startStation(int id,const Stop& stop,double marker) {
        auto& v=cars[id];
        const auto& lane=network.lanes[v.lane];
        const auto& h=scene.controls[stop.control];
        if (stationOccupants[stop.control]>=0 && stationOccupants[stop.control]!=id) return false;
        const auto here=positions[id];
        const auto side=crossXY(here.direction,h.position-here.point)<0 ? -1.0 : 1.0;
        const auto arrivalDir=h.kind==CT_BUS_STOP ? horizontal(h.forward)*((h.flags&CT_REVERSE_CONTROL) ? -1.0 : 1.0)
            : turn(horizontal(here.direction),side*std::clamp(h.value,-pi*.5,pi*.5));
        const auto exitAt=std::max(stop.end+.75,marker+v.spec.length*1.55);
        const auto end=lane.path.periodic ? exitAt : std::min(lane.path.size()-.1,exitAt);
        if (end-marker<2.3) return false;
        auto in=cubic(here.point,h.position,here.direction,arrivalDir,std::clamp(length(h.position-here.point)*.39,1.15,8.0));
        auto out=cubic(h.position,lane.path.at(end),arrivalDir,lane.path.direction(end),std::clamp(length(lane.path.at(end)-h.position)*.48,1.2,9.0));
        if (in.size()<.20 || out.size()<.20 || !clearDetour(id,in)) return false;
        stationOccupants[stop.control]=id;
        v.heldControl=stop.control;
        v.detour=Vehicle::Detour{std::move(in),std::move(out),v.lane,lane.path.wrap(end),Vehicle::Detour::entering,{},arrivalDir};
        v.along=0;
        return true;
    }

    void releaseStation(Vehicle& v) {
        if (v.heldControl>=0) stationOccupants[v.heldControl]=-1;
        v.heldControl=-1;
    }

    void arrived(int id) {
        auto& v=cars[id];
        if (v.detour) {
            auto& d=*v.detour;
            if (d.phase==Vehicle::Detour::entering) {
                d.phase=Vehicle::Detour::parked;
                v.dwellUntil=now+v.spec.dwell;
                v.state=scene.controls[v.heldControl].kind==CT_PARKING ? CT_PARKED : CT_DWELLING;
                return;
            }
            v.lane=d.destination;
            v.along=d.rejoin;
            v.route=-2;
            v.waitSince=inf;
            const bool changing=d.phase==Vehicle::Detour::changing;
            v.detour.reset();
            if (changing) v.nextPass=now+4;
            else registerVehicle(id);
            releaseStation(v);
        } else if (v.movement>=0) {
            v.lane=network.movements[v.movement].destination;
            v.movement=-1;
            v.route=-2;
            v.along=0;
            v.joinedAt=0;
            registerVehicle(id);
        } else if (v.route>=0) {
            auto& movement=network.movements[v.route];
            auto& node=network.junctions[movement.junction];
            if (node.occupant>=0 || node.queueStep!=queueStep || node.first!=id || !clearExit(id,movement)) return;
            node.occupant=id;
            v.heldJunction=movement.junction;
            v.movement=v.route;
            v.along=0;
            v.waitSince=inf;
            ++v.decisions;
            registerVehicle(id);
        }
    }

    void advance(int id,double dt) {
        auto& v=cars[id];
        if (v.dwellUntil>now) return;
        if (v.detour && v.detour->phase==Vehicle::Detour::parked) {
            auto& d=*v.detour;
            if (!clearAlong(id,d.destination,d.rejoin,2) || !clearDetour(id,d.exit)) return;
            d.path=std::move(d.exit);
            d.phase=Vehicle::Detour::leaving;
            v.along=0;
        } else if (!v.detour && v.heldControl>=0) releaseStation(v);
        const auto& active=path(v);
        const auto remaining=active.periodic ? inf : active.size()-v.along;
        if (!v.detour && v.movement<0 && v.route==-2 && remaining<std::max(12.0,v.speed*v.speed/6+4)) v.route=route(id);

        // The hazard distance is measured from the vehicle pivot. Subtract the overhang before braking.
        const auto half=v.spec.length*.5;
        double target=remaining;
        double caution=inf;
        int action=-1;
        const Stop* pullout=nullptr;
        bool detourObstacle=false;
        auto hold=[&](double s,int key=-1,const Stop* divert=nullptr) {
            if (s<=target) { target=s; action=key; pullout=divert; }
        };
        const auto lookahead=v.speed*v.speed/5+32;
        const auto current=v.movement>=0 || v.detour ? nullptr : &network.lanes[v.lane];
        const auto roadSpeed = v.detour ? (v.detour->phase==Vehicle::Detour::changing ?
            std::min({v.spec.maneuverability,network.lanes[v.lane].speed,network.lanes[v.detour->destination].speed}) :
            std::min(v.spec.maneuverability,2.8)) : v.movement>=0 ? network.movements[v.movement].speed : current->speed;
        double zoneSpeed=inf;
        double fasterZoneEnd=v.along;
        for (const auto& stop : stops(v)) {
            const auto& h=scene.controls[stop.control];
            if (stop.begin-v.along>lookahead) break;
            if (stop.end+half<v.along) continue;
            const auto before=std::max(0.0,stop.begin-half-.25);
            if (h.kind==CT_OBSTACLE) {
                if (stop.begin-v.along>=2.8 && v.along<before) detourObstacle=true;
                hold(std::max(before-v.along,0.0));
            } else if (h.kind==CT_SPEED_LIMIT) {
                const auto begin=stop.begin-half;
                const auto end=stop.end+half;
                if (begin<=v.along) zoneSpeed=std::min(zoneSpeed,h.value);
                else caution=std::min(caution,std::sqrt(h.value*h.value+(begin-v.along)*5.8));
                if (current && h.value>roadSpeed && begin<=fasterZoneEnd)
                    fasterZoneEnd=std::max(fasterZoneEnd,end);
            } else if (h.kind==CT_SIGNAL && current && !green(h) && v.along<=before+.12) {
                hold(std::max(before-v.along,0.0));
            } else if (h.kind==CT_STOP_LINE && current && !served(v,stop.control) && v.along<=before+.1) {
                hold(std::max(before-v.along,0.0),stop.control);
            } else if (current && v.spec.dwell>0 && !served(v,stop.control) && stationOccupants[stop.control]<0 &&
                        ((h.kind==CT_BUS_STOP && v.spec.vehicleClass==CT_BUS) || (h.kind==CT_PARKING && v.spec.vehicleClass==CT_CAR))) {
                const bool divert=stop.lateral>.63 || (h.kind==CT_PARKING && std::abs(h.value)>.05);
                const auto s=divert ? std::max(0.0,stop.begin-std::min(v.spec.length*.48,4.0)) : (stop.begin+stop.end)*.5;
                if (v.along<=s+.10) hold(std::max(s-v.along,0.0),stop.control,divert ? &stop : nullptr);
            }
        }
        const bool plannedStop=target<remaining-.001 || action>=0;
        const auto speed=std::min(v.spec.speed,current && zoneSpeed!=inf ? zoneSpeed : std::min(roadSpeed,zoneSpeed));
        if (current && zoneSpeed>roadSpeed && fasterZoneEnd>v.along)
            caution=std::min(caution,std::sqrt(roadSpeed*roadSpeed+(fasterZoneEnd-v.along)*5.8));

        // Do not start a junction movement until its departure lane has room for the whole vehicle.
        if (current && v.route>=0) {
            const auto& move=network.movements[v.route];
            const auto& node=network.junctions[move.junction];
            caution=std::min(caution,std::sqrt(move.speed*move.speed+std::max(0.0,remaining)*5.8));
            const auto gate=checkGate(v,move);
            if (node.occupant>=0 || node.queueStep!=queueStep || node.first!=id || gate.red || gate.stop>=0 || !clearExit(id,move)) {
                const auto delta=remaining-half-.3;
                hold(std::max(0.0,delta),gate.red ? -1 : gate.stop);
            }
        } else if (current && v.route==-1) {
            hold(std::max(0.0,remaining-half-.05));
        }

        double closestGap=inf, leaderSpeed=inf;
        if (!v.detour) {
            const auto& group=v.movement>=0 ? turnOccupants[v.movement] : laneOccupants[v.lane];
            for (auto other : group) {
                const auto& lead=cars[other];
                if (other==id || lead.detour || lead.lane!=v.lane || lead.movement!=v.movement) continue;
                const auto following=active.wrap(lead.along-v.along);
                if (following<=0) continue;
                const auto gap=following-half-lead.spec.length*.5-standstillGap;
                if (gap<closestGap) { closestGap=gap; leaderSpeed=lead.speed; }
                hold(std::max(0.0,gap));
                const auto follow=std::sqrt(lead.speed*lead.speed+std::max(0.0,gap)*5.8);
                caution=std::min(caution,follow);
                if (gap<10) caution=std::min(caution,lead.speed+std::max(0.0,gap)*.8);
            }
        }
        if (current && v.spec.speed>0 && v.heldJunction<0 && now>=v.nextLaneCheck) {
            const auto openEnd = !plannedStop && remaining<laneChangeReach(v)*2+v.spec.length &&
                (v.route==-1 || (v.route>=0 ? !continuesLane(v,v.route) :
                    std::none_of(current->exits.begin(),current->exits.end(),[&](int turn){ return continuesLane(v,turn); })));
            const auto pass = !plannedStop && now>=v.nextPass && v.speed>1 && leaderSpeed<=v.speed+.25 &&
                leaderSpeed+std::max(2.0,speed*.20)<speed && closestGap<std::max(9.0,v.speed*1.35);
            if (v.waitingForMerge || detourObstacle || openEnd || pass) {
                v.nextLaneCheck=now+.25;
                v.waitingForMerge=false;
                const auto waitForGap=openEnd && !detourObstacle && (v.route==-1 || (v.route==-2 &&
                    std::none_of(current->exits.begin(),current->exits.end(),[&](int turn){ return usableExit(v,turn); })));
                if ((detourObstacle || openEnd || pass) && changeLane(id,openEnd && !detourObstacle,
                        waitForGap,pass && !detourObstacle && !openEnd ? leaderSpeed+1.25 : -inf)) { advance(id,dt); return; }
            }
        }
        if (current && v.waitingForMerge) hold(std::max(0.0,remaining-half-minimumLaneChange(v)-1));
        const bool atLimit=target<remaining-.001 || action>=0 || (v.detour && v.detour->phase==Vehicle::Detour::entering);
        if (atLimit) caution=std::min(caution,std::sqrt(std::max(0.0,2*3.15*target)));
        auto desired=std::min({speed,caution,curveSpeed(v,active,v.along)});
        double poweredTime=dt;
        if (v.spec.vehicleClass==CT_TRUCK) {
            if (desired>v.speed) {
                constexpr double responseSeconds=.16;
                const double change=(1-v.throttle)*(-std::expm1(-dt/responseSeconds));
                poweredTime=dt-responseSeconds*change;
                v.throttle+=change;
            } else v.throttle=0;
        }
        auto velocity=std::clamp(desired,std::max(0.0,v.speed-6*dt),v.speed+v.spec.acceleration*poweredTime);
        auto travel=std::clamp((v.speed+velocity)*dt*.5,0.0,std::max(0.0,target));
        auto next=at(active,v.along+travel);
        if (travel>0 && !live(id,next)) {
            auto low=0.0, high=travel;
            for (int i=0;i<6;++i) {
                const auto middle=(low+high)*.5;
                if (live(id,at(active,v.along+middle))) low=middle;
                else high=middle;
            }
            travel=low;
            next=at(active,v.along+travel);
        }
        v.along=active.wrap(v.along+travel);
        v.distance+=travel;
        v.speed=std::min(velocity,travel*2/dt);
        v.state=v.speed>.06 ? CT_DRIVING : CT_WAITING;
        positions[id]=next;
        if (travel>0) trafficIndex.add(next.point,next.point,id);
        if (action>=0 && target-travel<=.10 && v.speed<=.36) {
            const auto& h=scene.controls[action];
            remember(v,action);
            v.speed=0;
            if (pullout) {
                if (startStation(id,*pullout,v.along)) return;
            } else {
                if (h.kind==CT_STOP_LINE) v.dwellUntil=now+1.05;
                else {
                    v.dwellUntil=now+v.spec.dwell;
                    v.heldControl=action;
                    stationOccupants[action]=id;
                }
                v.state=h.kind==CT_PARKING ? CT_PARKED : CT_DWELLING;
            }
        }
        if (!active.periodic && active.size()-v.along<=.012) {
            if (v.detour && v.detour->phase==Vehicle::Detour::entering) v.speed=0;
            arrived(id);
            positions[id]=at(v);
        }
    }

    using Staging = std::vector<std::vector<int>>;

    static bool fits(const Vehicle& v,const Lane& lane) {
        return (lane.classes&v.spec.vehicleClass) && lane.width+.15>=v.spec.width;
    }

    bool placeAt(int id,int laneId,double along,Staging& staging) {
        auto& v=cars[id];
        const auto& lane=network.lanes[laneId];
        along=lane.path.wrap(along);
        if (!lane.path.periodic && (along<.04 || along>lane.path.size()-.04)) return false;
        const auto view=at(lane.path,along);
        if (!live(id,view,standstillGap*.55) || obstacleAt(v,lane.path,along)) return false;
        v.lane=laneId;
        v.along=along;
        positions[id]=view;
        trafficIndex.add(view.point,view.point,id);
        auto& list=staging[laneId];
        auto slot=std::lower_bound(list.begin(),list.end(),along,[&](int other,double s) {
            return cars[other].along<s;
        });
        list.insert(slot,id);
        return true;
    }

    bool placeNear(int id,CtPoint here,CtPoint heading,double range,double deck,Staging& staging) {
        auto& v=cars[id];
        struct Candidate { double cost, s; int lane; };
        std::vector<Candidate> options;
        const CtPoint margin{range,range,0};
        network.laneIndex.visit(here-margin,here+margin,[&](Ref ref) {
            const auto& lane=network.lanes[ref.path];
            if (!fits(v,lane)) return;
            const auto q=project(lane.path,ref.segment,here);
            if (q.separation>range || std::abs(q.point.z-here.z)>deck) return;
            const double alignment=dot(horizontal(heading),horizontal(q.direction));
            const double seatCost=q.separation + (1-alignment)*4.5 + std::abs(q.point.z-here.z)*1.8;
            if (lane.path.size()<v.spec.length*.50+.15) return;
            // At a loop's internal cut, the lane remains drivable under the vehicle's rear overhang.
            const auto loopEntry=lane.from>=0 && network.junctions[lane.from].loopRoad==lane.road;
            const auto first=loopEntry ? .04 : std::min(v.spec.length*.5,lane.path.size()*.45);
            const auto s=lane.path.periodic ? lane.path.wrap(q.along) : std::clamp(q.along,first,lane.path.size()-.07);
            options.push_back({seatCost,s,ref.path});
        });
        std::sort(options.begin(),options.end(),[](const auto& a,const auto& b) {
            if (a.cost!=b.cost) return a.cost<b.cost;
            if (a.lane!=b.lane) return a.lane<b.lane;
            return a.s<b.s;
        });
        for (const auto& c : options)
            for (double offset : {0.0,-2.0,2.0,-4.0,4.0,-7.0,7.0,-10.0,10.0})
                if (placeAt(id,c.lane,c.s+offset,staging)) return true;
        return false;
    }

    bool placeBetween(int id,int lane,double begin,double end,Staging& staging) {
        if (end<begin) return false;
        if (placeAt(id,lane,begin,staging) || placeAt(id,lane,(begin+end)*.5,staging) ||
            placeAt(id,lane,end,staging)) return true;
        const auto step=std::clamp(cars[id].spec.length*.33,.50,2.00);
        for (auto s=begin+step;s<end;s+=step) {
            if (placeAt(id,lane,s,staging)) return true;
        }
        return false;
    }

    bool placeOnLane(int id,int laneId,Staging& staging) {
        const auto& v=cars[id];
        const auto& lane=network.lanes[laneId];
        if (!fits(v,lane)) return false;
        const auto half=v.spec.length*.5;
        const auto end=lane.path.size()-half-.10;
        auto lower=half+.10;
        for (int other:staging[laneId]) {
            const auto& lead=cars[other];
            const auto clearance=half+lead.spec.length*.5+standstillGap;
            if (placeBetween(id,laneId,lower,std::min(end,lead.along-clearance),staging)) return true;
            lower=std::max(lower,lead.along+clearance);
            if (lower>end) return false;
        }
        return placeBetween(id,laneId,lower,end,staging);
    }

    void placeVehicles(int (*progress)(double, void*), void* context) {
        auto checkpoint=[&](std::size_t n) {
            if (n%64==0 && progress && !progress(0,context)) throw std::runtime_error("Traffic trace canceled.");
        };
        Staging staging(network.lanes.size());
        std::vector<int> offNetwork;
        for (int i=0;i<int(cars.size());++i) {
            checkpoint(i);
            const auto& spec=cars[i].spec;
            if (!placeNear(i,spec.position,spec.forward,12.0,std::max(2.4,spec.height*.75),staging))
                offNetwork.push_back(i);
        }
        std::vector<int> depot;
        for (std::size_t k=0;k<offNetwork.size();++k) {
            checkpoint(k);
            const auto id=offNetwork[k];
            const auto& spec=cars[id].spec;
            if (!spec.hasArchivedPose ||
                !placeNear(id,spec.archivedPosition,spec.archivedForward,32.0,std::max(4.0,spec.height),staging))
                depot.push_back(id);
        }
        if (depot.empty()) return;

        std::array<std::vector<int>,3> laneDecks;
        std::array<std::size_t,3> cursor{};
        auto laneClass=[](std::uint32_t mask) -> std::size_t {
            return mask==CT_CAR ? 0 : mask==CT_BUS ? 1 : 2;
        };
        for (int id=0;id<int(network.lanes.size());++id) {
            const auto& lane=network.lanes[id];
            for (std::size_t type=0;type<laneDecks.size();++type)
                if (lane.classes&(1u<<type)) laneDecks[type].push_back(id);
        }
        for (auto& deck:laneDecks) {
            std::sort(deck.begin(),deck.end(),[&](int a,int b) {
                const auto key=[&](int lane) {
                    return scramble(scene.seed^scramble(std::uint32_t(lane)+1));
                };
                return key(a)<key(b);
            });
        }
        // Place the least flexible and widest vehicles before small vehicles can occupy their lanes.
        std::stable_sort(depot.begin(),depot.end(),[&](int a,int b) {
            const auto& left=cars[a].spec;
            const auto& right=cars[b].spec;
            const auto x=laneDecks[laneClass(left.vehicleClass)].size();
            const auto y=laneDecks[laneClass(right.vehicleClass)].size();
            if (x!=y) return x<y;
            if (left.width!=right.width) return left.width>right.width;
            return left.length>right.length;
        });
        for (std::size_t k=0;k<depot.size();++k) {
            checkpoint(k);
            const auto id=depot[k];
            const auto type=laneClass(cars[id].spec.vehicleClass);
            auto& lane=cursor[type];
            const auto& deck=laneDecks[type];
            for (std::size_t trial=0;trial<deck.size();++trial) {
                auto candidate=deck[lane];
                lane=(lane+1)%deck.size();
                if (placeOnLane(id,candidate,staging)) break;
            }
            if (cars[id].lane<0)
                throw std::runtime_error("Unable to place vehicle "+std::to_string(id+1)+
                    ". Add usable road space for its class and dimensions.");
        }
    }

public:
    explicit Traffic(const CtScene& source, int (*progress)(double, void*), void* context) :
        network(source,progress,context), scene(source), positions(source.vehicleCount),
        stationOccupants(source.controlCount,-1), laneOccupants(network.lanes.size()), turnOccupants(network.movements.size()),
        now(source.times[0]) {
        cars.reserve(scene.vehicleCount);
        order.reserve(scene.vehicleCount);
        for (std::uint32_t i=0;i<scene.vehicleCount;++i) {
            const auto& model=scene.vehicles[i];
            Vehicle vehicle{};
            vehicle.spec=model;
            // The authored truck limit is converted to longitudinal traction at the wheels.
            if (model.vehicleClass==CT_TRUCK) vehicle.spec.acceleration*=.813;
            if (!(model.wheelbase>0 && std::isfinite(model.wheelbase))) vehicle.spec.wheelbase=.63*model.length;
            cars.push_back(std::move(vehicle));
            largestRadius=std::max(largestRadius,std::hypot(model.width,model.length)*.5);
        }
        placeVehicles(progress,context);
    }

    void run(CtPose* output,int (*progress)(double, void*),void* context) {
        std::size_t steps=0;
        const auto duration=scene.times[scene.timeCount-1]-scene.times[0];
        auto report=[&](double f) {
            if (progress && !progress(f,context)) throw std::runtime_error("Traffic trace canceled.");
        };
        for (std::uint32_t sample=0;sample<scene.timeCount;++sample) {
            nextSample=sample;
            while (now<scene.times[sample]-1e-10) {
                const auto dt=std::min(1.0/40,scene.times[sample]-now);
                populate();
                for (int id : order) advance(id,dt);
                now+=dt;
                if (steps++%20==0) report(std::clamp((now-scene.times[0])/duration,0.0,1.0));
            }
            now=scene.times[sample];
            for (std::size_t i=0;i<cars.size();++i) {
                const auto& v=cars[i];
                const auto& p=path(v);
                const auto here=positions[i];
                const auto a=p.periodic ? v.along-.85 : std::max(0.0,v.along-.85);
                const auto b=p.periodic ? v.along+.85 : std::min(p.size(),v.along+.85);
                const auto bend=angle(p.direction(a),p.direction(b));
                const auto steering=std::clamp(std::atan2(v.spec.wheelbase*bend,std::max(.25,b-a)),-.8,.8);
                *output++={here.point,here.direction,v.distance,v.speed,steering,v.state};
            }
        }
        report(1);
    }
};

void require(bool valid,const char* message) {
    if (!valid) throw std::runtime_error(message);
}

bool within(double value,double low,double high) { return value>=low && value<=high; }
bool pointValid(CtPoint p) {
    return within(p.x,-1e7,1e7) && within(p.y,-1e7,1e7) && within(p.z,-1e7,1e7);
}

void validate(const CtScene& s, const CtPose* poses,std::size_t capacity) {
    require(s.pointCount<=maxPoints && s.points,"Road points are missing or exceed the supported count.");
    require(s.roadCount && s.roadCount<=20'000 && s.roads,"Add at least one valid road spline.");
    require(s.crossCount<=20'000 && (!s.crossCount || s.crosses),"Crossing data is missing or exceeds the supported count.");
    require(s.controlCount<=20'000 && (!s.controlCount || s.controls),"Traffic control data is missing or exceeds the supported count.");
    require(s.vehicleCount && s.vehicleCount<=8'000 && s.vehicles,"Add at least one vehicle with a valid traffic rig.");
    require(s.timeCount && s.timeCount<=1'000'000 && s.times,"Set a valid traffic trace range.");
    const auto poseCount=std::uint64_t(s.vehicleCount)*s.timeCount;
    require(poses && capacity>=poseCount && poseCount<=16'000'000,"The trace exceeds the supported pose capacity.");
    require(!s.signalValueCount || s.signalValues,"The animated traffic light samples are missing.");
    require(within(s.times[0],-1e7,1e7),"Trace start time is out of range.");
    for (std::uint32_t i=1;i<s.timeCount;++i)
        require(s.times[i]>s.times[i-1] && within(s.times[i]-s.times[0],0,86'400),"Trace times must increase within a 24-hour window.");
    const auto duration=s.times[s.timeCount-1]-s.times[0];
    require(ct_trace_size_fits(s.vehicleCount,s.timeCount,duration),"The requested simulation exceeds the supported trace budget.");
    for (std::uint32_t i=0;i<s.pointCount;++i) require(pointValid(s.points[i]),"A spline point is out of range.");
    for (std::uint32_t i=0;i<s.roadCount;++i) {
        const auto& r=s.roads[i];
        require(r.forwardLanes<=32 && r.backwardLanes<=32 && (r.classes&~7u)==0 &&
                within(r.width,.65,20) && within(r.shift,-500,500) && within(r.speed,0,120),"A road has invalid lane settings.");
    }
    for (std::uint32_t i=0;i<s.crossCount;++i)
        require(within(s.crosses[i].speed,0,120),"A crossing has an invalid speed limit.");
    for (std::uint32_t i=0;i<s.controlCount;++i) {
        const auto& h=s.controls[i];
        require(pointValid(h.position) && pointValid(h.forward) && within(h.length,.015,500) && within(h.width,.015,500) &&
                h.kind>=CT_BUS_STOP && h.kind<=CT_SIGNAL,"A traffic helper has invalid geometry or type.");
        if (h.kind==CT_SPEED_LIMIT) require(within(h.value,0,120),"A speed limiter has an invalid speed.");
        if (h.kind==CT_PARKING) require(within(h.value,-2*pi,2*pi),"A parking bay has an invalid access angle.");
        if (h.kind==CT_SIGNAL && (h.flags&CT_ANIMATED_SIGNAL)) {
            require(h.firstSignalValue<=s.signalValueCount && s.timeCount<=s.signalValueCount-h.firstSignalValue,
                    "A traffic light has too few animated samples.");
            for (std::uint32_t j=0;j<s.timeCount;++j)
                require(std::isfinite(s.signalValues[h.firstSignalValue+j]),"An animated traffic light has an invalid sample.");
        } else if (h.kind==CT_SIGNAL) require(within(h.period,1.0/4800,86400),"A traffic light has an invalid period.");
    }
    for (std::uint32_t i=0;i<s.vehicleCount;++i) {
        const auto& v=s.vehicles[i];
        require(pointValid(v.position) && pointValid(v.forward) && within(v.length,.25,40) && within(v.width,.25,12) &&
                within(v.height,.20,15) && within(v.acceleration,0,50) && within(v.maneuverability,0,120) &&
                within(v.speed,0,120) && within(v.dwell,0,86'400) &&
                (v.vehicleClass==CT_CAR || v.vehicleClass==CT_BUS || v.vehicleClass==CT_TRUCK),"A vehicle has invalid dimensions or drive settings.");
        require(!v.hasArchivedPose || (pointValid(v.archivedPosition) && pointValid(v.archivedForward)),
                "A vehicle has an invalid archived pose.");
    }
}
} // namespace

extern "C" CT_DRIVING_API int ct_simulate_progress(const CtScene* scene,CtPose* poses,std::size_t poseCapacity,
    char* error,std::size_t errorCapacity,int (*progress)(double, void*),void* context) {
    if (error && errorCapacity) error[0]='\0';
    try {
        require(scene!=nullptr,"Traffic scene data was not supplied.");
        validate(*scene,poses,poseCapacity);
        if (progress && !progress(0,context)) throw std::runtime_error("Traffic trace canceled.");
        Traffic traffic(*scene,progress,context);
        traffic.run(poses,progress,context);
        return 0;
    } catch (const std::exception& e) {
        if (error && errorCapacity) std::snprintf(error,errorCapacity,"%s",e.what());
    } catch (...) {
        if (error && errorCapacity) std::snprintf(error,errorCapacity,"Unable to complete the traffic trace.");
    }
    return 1;
}

extern "C" CT_DRIVING_API int ct_simulate(const CtScene* scene,CtPose* poses,std::size_t poseCapacity,
    char* error,std::size_t errorCapacity) {
    return ct_simulate_progress(scene,poses,poseCapacity,error,errorCapacity,nullptr,nullptr);
}
