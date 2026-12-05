#pragma once

#include <max.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace ct_lane_driver {

// Poses, vehicle dimensions and speeds use the current scene's coordinate units.
struct Input {
    Matrix3 pose;
    float halfLength, halfWidth, height, rearAxleY, wheelbase;
    float speed, maxSpeed, maneuverSpeed, steering, driverFactor, alignmentBias, metresPerUnit;
    bool reversing{}, dwelling{};
    float stationAdvanceScale{1.f};
};

struct Probe {
    Point3 point, vehicleRight, predictedForward;
    int depth;
    bool interior;
};

struct Sample {
    double score{}, coverage{};
    float speedLimit=std::numeric_limits<float>::infinity();
    double stationWeight{}, interiorWeight{};
};

struct Decision {
    float steeringRate;
    bool accelerating;
    float stationRatio{};
};

// Current chassis pose followed by the chosen projected pose at each search depth.
using ForecastPath = std::array<Matrix3,8>;

namespace detail {

constexpr int angleCount=21;
constexpr int forecastSteps=12;
constexpr int searchDepth=7;
constexpr int treeSlots=2<<searchDepth;
static_assert(std::tuple_size_v<ForecastPath> == searchDepth+1);

struct Trajectory {
    std::array<Matrix3,forecastSteps> poses;
    float tangent;
};

struct Forecast {
    std::array<Trajectory,angleCount> trajectories;
    float steeringScale;
};

inline Forecast forecast(const Input& input,float distance) {
    const float stepCm=((std::abs(distance)/3.f)*input.metresPerUnit)*100.f;
    const float spacing=std::min(.3f,1.f/(stepCm+.01f));
    Forecast result{};
    result.steeringScale=float(double(spacing)*(1.01-double(std::exp(-stepCm*100.f))));
    for (int i=0;i<angleCount;++i) {
        auto& candidate=result.trajectories[i];
        const float angle=std::clamp(float(i-angleCount/2)*spacing-input.steering,-1.f,1.f);
        candidate.tangent=std::tan(angle);
        const float lateralStep=candidate.tangent*distance;
        Matrix3 pose;
        for (auto& sample:candidate.poses) {
            const auto forward=pose.GetRow(1);
            const auto axle=pose.GetTrans()+forward*input.rearAxleY;
            const auto next=(forward*(input.wheelbase+distance)+pose.GetRow(0)*lateralStep).Normalize();
            pose.SetRow(0,CrossProd(next,pose.GetRow(2)));
            pose.SetRow(1,next);
            pose.SetTrans(axle+next*(distance-input.rearAxleY));
            sample=pose;
        }
    }
    return result;
}

inline Sample combine(Sample a,Sample b) {
    return {a.score+b.score,a.coverage+b.coverage,std::min(a.speedLimit,b.speedLimit),
            a.stationWeight+b.stationWeight,a.interiorWeight+b.interiorWeight};
}

struct Branch {
    Matrix3 pose;
    Sample sample;
};

inline int preferred(const std::array<Sample,2>& scores) {
    return scores[0].score>scores[1].score?0:1;
}

struct RecordedTree {
    std::array<Matrix3,treeSlots> poses;
    std::array<int,treeSlots/2> preferredChild;

    void CopyPath(int branch,ForecastPath& path) const {
        int node=2+branch;
        for (int depth=1;depth<searchDepth;++depth) {
            path[depth]=poses[node];
            node=2*node+preferredChild[node];
        }
        path[searchDepth]=poses[node];
    }
};

template<class Query,class Random,class Projection>
struct Search {
    const Input& input;
    const Forecast& prediction;
    Query& query;
    Random& rand11;
    Projection& project;

    Branch evaluate(const Matrix3& previous,int index,int depth) {
        const auto& trajectory=prediction.trajectories[index];
        const auto predicted=trajectory.poses[depth+4]*previous;
        const auto pose=project(predicted);
        const float length=input.halfLength+float(depth+4)*std::abs(input.speed)*.01f;
        const float width=input.halfWidth;
        const float jitter=rand11();
        const float cap=input.maneuverSpeed/(std::abs(trajectory.tangent)+1.e-5f);
        Sample sample{0,0,std::min(input.maxSpeed,cap)};
        const auto right=input.pose.GetRow(0);
        const auto forward=predicted.GetRow(1);
        auto probe=[&](float x,float y,bool interior) {
            sample=combine(sample,query(Probe{Point3(x,y,0.f)*pose,right,forward,depth,interior}));
        };
        probe(jitter*width,length,false);
        probe(-jitter*width,-length,false);
        const float upper=(.5f*jitter+.5f)*length;
        const float lower=(.5f*jitter-.5f)*length;
        probe(-width,upper,false);
        probe(-width,lower,false);
        probe(width,-upper,false);
        probe(width,-lower,false);
        probe(-.4f*width,-.6f*length,true);
        probe(-.4f*width,.6f*length,true);
        probe(.4f*width,-.6f*length,true);
        probe(.4f*width,.6f*length,true);
        return {pose,sample};
    }

    template<bool recordPath = false>
    std::array<Sample,2> tree(const Matrix3& pose,int center,int depth,RecordedTree* recorded = nullptr,int node = 1) {
        auto left=evaluate(pose,center-1,depth);
        auto right=evaluate(pose,center+1,depth);
        if (depth<searchDepth) {
            const auto leftNext=tree<recordPath>(left.pose,center-1,depth+1,recorded,2*node);
            const int bestLeft=preferred(leftNext);
            left.sample=combine(left.sample,leftNext[bestLeft]);
            const auto rightNext=tree<recordPath>(right.pose,center+1,depth+1,recorded,2*node+1);
            const int bestRight=preferred(rightNext);
            right.sample=combine(right.sample,rightNext[bestRight]);
            if constexpr (recordPath) {
                recorded->preferredChild[2*node]=bestLeft;
                recorded->preferredChild[2*node+1]=bestRight;
            }
        }
        if constexpr (recordPath) {
            recorded->poses[2*node]=left.pose;
            recorded->poses[2*node+1]=right.pose;
        }
        return {left.sample,right.sample};
    }
};
template<bool recordPath,class Query,class Random,class Projection>
Decision decide(const Input& input,Query& query,Random& rand11,Projection& project,ForecastPath* path) {
    const float distance=.025f*input.speed;
    const auto coasting=detail::forecast(input,distance);
    float advanceDistance=(.08f/input.metresPerUnit)*input.stationAdvanceScale;
    if (input.reversing) advanceDistance=-advanceDistance*.3f;
    const auto advancing=detail::forecast(input,distance+advanceDistance);
    detail::Search coastSearch{input,coasting,query,rand11,project};
    detail::Search advanceSearch{input,advancing,query,rand11,project};
    std::array<RecordedTree,recordPath ? 2 : 0> recorded;
    const auto coast=coastSearch.template tree<recordPath>(input.pose,angleCount/2,1,
        recordPath ? &recorded[0] : nullptr);
    const auto advance=advanceSearch.template tree<recordPath>(input.pose,angleCount/2,1,
        recordPath ? &recorded[1] : nullptr);
    const int coastSide=preferred(coast), advanceSide=preferred(advance);
    const auto& best=advance[advanceSide];
    const auto& bestCoast=coast[coastSide];
    const double steeringDelta=(advance[1].score-advance[0].score)*double(.05f);
    const float rate=input.dwelling ? 0.f : (-std::clamp(float(steeringDelta),-1.f,1.f)*coasting.steeringScale)*5.f;
    const bool clear=best.coverage>0 || best.coverage>bestCoast.coverage;
    const bool accelerating=!input.dwelling && clear &&
        std::abs(input.speed)+.01f/input.metresPerUnit<best.speedLimit*input.driverFactor;
    if constexpr (recordPath) {
        (*path)[0]=input.pose;
        if (accelerating) recorded[1].CopyPath(advanceSide,*path);
        else recorded[0].CopyPath(coastSide,*path);
    }
    return {rate,accelerating,bestCoast.interiorWeight>0 ? float(bestCoast.stationWeight/bestCoast.interiorWeight) : 0.f};
}
} // namespace detail

inline constexpr std::size_t kForecastRandomDraws = 2 * (detail::treeSlots - 2);

template<class Query,class Random,class Projection>
bool exitClear(const Input& input,float distance,Query&& query,Random&& rand11,Projection&& project) {
    const auto prediction=detail::forecast(input,distance);
    detail::Search search{input,prediction,query,rand11,project};
    const auto scores=search.tree(input.pose,detail::angleCount/2,1);
    return scores[detail::preferred(scores)].coverage>0;
}

template<class Query,class Random,class Projection>
Decision decide(const Input& input,Query&& query,Random&& rand11,Projection&& project,
                ForecastPath* path = nullptr) {
    if (path) return detail::decide<true>(input,query,rand11,project,path);
    return detail::decide<false>(input,query,rand11,project,path);
}

} // namespace ct_lane_driver
