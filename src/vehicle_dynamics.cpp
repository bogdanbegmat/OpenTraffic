#include "vehicle_dynamics.h"
#include "fleet_stops.hpp"
#include "lane_driver.hpp"

#include <algorithm>
#include <cmath>
#include <future>
#include <numbers>
#include <stdexcept>
#include <thread>
#include <utility>

namespace ct {
namespace {
namespace road = ct_reference_road;
namespace driving = ct_lane_driver;
constexpr float physicsStep=.033f;

road::Vec3 roadPoint(Point3 p) { return {p.x,p.y,p.z}; }
Point3 maxPoint(road::Vec3 p) { return {p.x,p.y,p.z}; }
Matrix3 matrix(const road::Pose& p) {
    return {maxPoint(p.right),maxPoint(p.forward),maxPoint(p.up),maxPoint(p.point)};
}
CtPoint vector(Point3 v, double divisor = 1.) {
    return {v.x/divisor,v.y/divisor,v.z/divisor};
}
CtSuspensionFrame suspensionFrame(const Matrix3& m,double units) {
    return {vector(m.GetTrans(),units),vector(m.GetRow(0)),vector(m.GetRow(1)),vector(m.GetRow(2))};
}

template<size_t... I>
auto curves(const DriveRig& rig,double units,std::index_sequence<I...>) {
    const double length=rig.suspension.halfLength, width=rig.suspension.halfWidth;
    // Imported rigs preserve the original scalar key selection. New bindings keep
    // the sampled chassis and contacts so quantization cannot lift a parked wheel.
    return std::array<ScalarCurveReducer,sizeof...(I)>{
        ScalarCurveReducer(rig.nativeOffsets && I<18 ? 0.f :
            float(.002*(I<9 ? width/length : I<18 ? width*units : 1.)))...};
}

void applyPlacement(DriveActorState& car,const road::Placement& placement,double units) {
    if (placement.accepted) {
        car=DriveActorState{};
        car.base=matrix(placement.pose);
        car.suspension.chassis=suspensionFrame(car.base,units);
        car.phase=placement.phase;
    }
    car.factor=placement.speedFactor;
}

float alignmentBias(const DriveActorState& car) {
    return car.hasTakenStep ? std::sqrt(.5f+.5f*std::sin(float(car.phase))) : 1.f;
}

bool validRig(const DriveRig& rig) {
    const auto& shape=rig.suspension;
    if (rig.settings.wheelbase<=.05 || shape.halfWidth<=.01 || shape.halfLength<=.01 ||
        shape.height<=.01 || (shape.wheelCount!=4 && shape.wheelCount!=6)) return false;
    for (size_t i=0;i<shape.wheelCount;++i)
        if (shape.wheels[i].radius<=.005) return false;
    return true;
}

std::vector<road::Road> layoutRoads(const std::vector<DriveRoad>& roads,double units) {
    std::vector<road::Road> layout;
    layout.reserve(roads.size());
    for (const auto& data:roads) {
        const auto& r=data.settings;
        if (r.forwardLanes>32 || r.backwardLanes>32 || r.width<=.05 || !std::isfinite(r.width))
            throw std::runtime_error("Invalid lane width or lane count.");
        layout.push_back({data.points.data(),data.points.size(),r.forwardLanes,r.backwardLanes,r.classes,
            bool(r.flags&CT_ROAD_CLOSED),bool(r.flags&CT_ROAD_REVERSE),float(r.width*units),float(r.shift*units),
            float(r.speed),float(r.speed*3.6)});
    }
    return layout;
}

road::SpawnVehicle spawnShape(const DriveRig& rig,double units) {
    const auto& shape=rig.suspension;
    const unsigned kind=rig.settings.vehicleClass==CT_TRUCK?2u:rig.settings.vehicleClass==CT_BUS?1u:0u;
    return {float(shape.halfWidth*units),float(shape.halfLength*units),
        float(rig.settings.wheelbase*units),float(shape.height*units),kind};
}

Matrix3 projectOnRoad(const road::Network& network,const Matrix3& current,float tolerance) {
    const road::Pose input{roadPoint(current.GetTrans()),roadPoint(current.GetRow(1)),
                          roadPoint(current.GetRow(0)),roadPoint(current.GetRow(2))};
    const auto pose=network.align(input,tolerance);
    return pose==input ? current : matrix(pose);
}

driving::Input driverInput(const DriveActorState& car,const DriveRig& rig,const road::SpawnVehicle& shape,
                          double rearY,double units,float kmhPerUnitPerSecond,float bias) {
    return {car.base,shape.halfLength,shape.halfWidth,shape.verticalTolerance,float(rearY*units),
        shape.extraLength,car.speed,float(rig.settings.speed*3.6)/kmhPerUnitPerSecond,
        float(rig.settings.maneuverability*3.6)/kmhPerUnitPerSecond,car.steering,car.factor,bias,float(1./units)};
}

driving::Sample sampleRoad(const road::Network& network,const driving::Input& input,unsigned kind,
                          const driving::Probe& p,FleetStopIntent intent={}) {
    const auto sample=network.query({roadPoint(p.point),roadPoint(p.vehicleRight),roadPoint(p.predictedForward),
        input.height,p.depth,kind,p.interior,input.alignmentBias,intent.busStop,intent.parking});
    return {sample.score+sample.stationWeight,sample.onRoad?1.:-100.,network.sceneSpeed(sample.speed,input.metresPerUnit),
        sample.stationWeight,sample.progress};
}

void advanceRandomState(DriveActorState& car,RandGenerator& random) {
    car.hasPlan=!car.hasPlan || random.Rand01()>.5f;
    if (random.Rand01()<.001f) random.rand();
}

float stepVehicle(DriveActorState& car,const driving::Decision& decision,const DriveRig& rig,
                  double rearY,double units,const CtWheelContact& surface,bool reversing=false) {
    constexpr float step=physicsStep;
    auto& base=car.base;
    const float distance=car.speed*step;
    const float steer=car.steering+float(decision.steeringRate)*step;
    std::rotate(car.history.begin(),car.history.begin()+1,car.history.end());
    car.history.back()=steer;
    const float angle=(car.history[3]+car.history[2]+car.history[1]+car.history[0])*.25f;
    car.steering=std::clamp(steer,-1.f,1.f);
    const float metresPerUnit=float(1./units);
    const float turn=(distance/float(rig.settings.wheelbase*units))*std::tan(angle);
    const float pivot=float(rearY*units);
    base.SetTrans(base.GetTrans()+base.GetRow(1)*pivot);
    Matrix3 heading;
    heading.RotateZ(turn);
    base=heading*base;
    base.SetTrans(base.GetTrans()+base.GetRow(1)*(distance-pivot));
    car.frontRoll+=distance/float(rig.suspension.wheels[0].radius*units)/std::cos(angle);
    car.rearRoll+=distance/float(rig.suspension.wheels[2].radius*units);
    const float previousSpeed=car.speed;
    const float traction=(float(rig.settings.acceleration)/metresPerUnit)*car.factor;
    const float target=decision.accelerating?traction:-std::abs(car.speed)-traction;
    car.acceleration+=.2f*(target-car.acceleration);
    const float speedDelta=car.acceleration*step;
    if (speedDelta>0.f) car.speed+=reversing ? -speedDelta : speedDelta;
    else if (car.speed<0.f) car.speed=std::min(0.f,car.speed-speedDelta);
    else car.speed=std::max(0.f,car.speed+speedDelta);
    ct_advance_suspension(car.suspension,rig.suspension,suspensionFrame(base,units),previousSpeed/units,car.speed/units,turn,step,units,surface);
    constexpr float fullTurn=2.f*std::numbers::pi_v<float>;
    car.phase+=.01f*(distance*metresPerUnit);
    if (car.phase>fullTurn) car.phase-=fullTurn;
    car.hasTakenStep=true;
    return angle;
}

std::array<float,kRigCurveChannelCount> channels(const DriveActorState& car,float physicalSteer,double units) {
    const auto& body=car.suspension.chassis;
    const CtPoint vectors[]{body.right,body.forward,body.up,
        {body.position.x*units,body.position.y*units,body.position.z*units}};
    std::array<float,kRigCurveChannelCount> output{};
    size_t i=0;
    for (auto v:vectors) {
        output[i++]=float(v.x); output[i++]=float(v.y); output[i++]=float(v.z);
    }
    for (double travel:car.suspension.extension) output[i++]=float(travel*units);
    output[18]=car.frontRoll; output[19]=car.rearRoll; output[20]=-physicalSteer;
    return output;
}

using ReducedCurves=std::array<ScalarCurveReducer,kRigCurveChannelCount>;

void appendSample(ReducedCurves& output,const DriveActorState& car,float physicalSteer,double units,TimeValue tick) {
    const auto values=channels(car,physicalSteer,units);
    for (size_t j=0;j<output.size();++j) output[j].Add({values[j],tick});
}

std::shared_ptr<const RigCurves> finishTrace(ReducedCurves& output,const DriveRig& rig) {
    if (rig.nativeOffsets)
        for (auto& curve:output) curve.Finish();
    return MakeRigCurves(output);
}

struct FleetDriver {
    DriveActorState& car;
    ReducedCurves output;
    std::array<float,driving::kForecastRandomDraws> jitter;
    double rearY;
    FleetStops stops;
    RandGenerator stopRandom;
    bool excludedAtRest=false;

    FleetDriver(const DriveRig& rig,double units,const road::Placement& placement,DriveActorState& state)
        : car(state), output(curves(rig,units,std::make_index_sequence<kRigCurveChannelCount>{})),
          rearY(rig.suspension.wheels[0].center.y-rig.settings.wheelbase) {
        applyPlacement(car,placement,units);
        stopRandom.srand(placement.driverId);
    }
};
} // namespace

float DrawActorPhase(RandGenerator& random) {
    return random.Rand01()*std::numbers::pi_v<float>*2.f;
}

std::shared_ptr<const RigCurves> DriveOnRoad(const std::vector<DriveRoad>& roads,const DriveRig& rig,
    TimeValue first,TimeValue last,int ticksPerFrame,double units,RandGenerator& random,DriveActorState& car,
    const CtWheelContact& surface,const std::function<bool(double)>& progress,const ReadDriveSignals& readSignals) {
    const TraceTicks ticks(first,last,ticksPerFrame);
    if (!ticks.Count() || !surface || !validRig(rig)) return {};
    const auto layout=layoutRoads(roads,units);
    const road::Network network(layout.data(),layout.size(),.1f/float(1./units));
    if (!network.size()) return {};
    const auto shape=spawnShape(rig,units);
    const double rearY=rig.suspension.wheels[0].center.y-rig.settings.wheelbase;
    const float tolerance=shape.verticalTolerance;
    const auto placement=network.placeSingle(random,shape.halfWidth,shape.halfLength,shape.extraLength,tolerance,shape.classIndex);
    if (rig.nativeOffsets && !placement.accepted) return {};
    applyPlacement(car,placement,units);
    auto project=[&](const Matrix3& current) { return projectOnRoad(network,current,tolerance); };
    auto rand11=[&](){return random.Rand11();};
    auto output=curves(rig,units,std::make_index_sequence<kRigCurveChannelCount>{});
    DriveSignalLayers signals;
    for (size_t i=0;i<ticks.Count();++i) {
        if (i%8==0 && !progress(double(i)/ticks.Count())) throw std::runtime_error("Trace cancelled.");
        const float kmhPerUnitPerSecond=float(.001/units)*3600.f;
        const auto input=driverInput(car,rig,shape,rearY,units,kmhPerUnitPerSecond,alignmentBias(car));
        const TimeValue tick=ticks.At(i);
        if (readSignals) readSignals(tick,kmhPerUnitPerSecond,signals);
        const Point3 front=Point3(0.f,input.halfLength,0.f)*input.pose;
        const Point3 forward=input.pose.GetRow(1);
        auto query=[&](const driving::Probe& p) {
            auto result=sampleRoad(network,input,shape.classIndex,p);
            if (readSignals) result.speedLimit=SignalLimit(signals,front,forward,p.point,p.depth,tolerance,result.speedLimit);
            return result;
        };
        const auto decision=driving::decide(input,query,rand11,project);
        advanceRandomState(car,random);
        const float angle=stepVehicle(car,decision,rig,rearY,units,surface);
        // A newly set-up rig has an authored start. Use it if the random lane
        // position leaves a wheel over a hole at the very first physics step.
        if (i==0 && rig.nativeOffsets && car.suspension.contacts<rig.suspension.wheelCount) return {};
        car.base=project(car.base);
        appendSample(output,car,angle,units,tick);
    }
    return finishTrace(output,rig);
}

std::vector<std::shared_ptr<const RigCurves>> DriveFleet(const std::vector<DriveRoad>& roads,
    std::span<const DriveRig> rigs, TimeValue first, TimeValue last, int ticksPerFrame,
    double units, RandGenerator& random, std::span<DriveActorState> states,
    const CtWheelContact& surface, const std::function<bool(double)>& progress,
    const ReadDriveSignals& readSignals,std::span<const road::Crossing> crossings,
    std::span<const road::SpawnObstacle> obstacles,const ReadFleetControls& readControls,
    std::span<const road::SpecialStrip> specialStrips) {
    if (states.size()!=rigs.size()) return {};
    if (rigs.size()==1 && crossings.empty() && obstacles.empty() && !readControls && specialStrips.empty()) {
        auto trace=DriveOnRoad(roads,rigs.front(),first,last,ticksPerFrame,units,random,states.front(),surface,progress,readSignals);
        if (trace) return {std::move(trace)};
        return {};
    }
    const TraceTicks ticks(first,last,ticksPerFrame);
    if (!ticks.Count() || rigs.empty() || !surface || !std::isfinite(units) || units<=0 ||
        !std::all_of(rigs.begin(),rigs.end(),validRig)) return {};
    if (!progress(0)) throw std::runtime_error("Trace cancelled.");
    const float metresPerUnit=float(1./units);
    const float kmhPerUnitPerSecond=float(.001/units)*3600.f;
    const auto layout=layoutRoads(roads,units);
    const road::Network network(layout.data(),layout.size(),.1f/metresPerUnit,crossings,specialStrips,kmhPerUnitPerSecond);
    if (!network.size()) return {};

    std::vector<road::SpawnVehicle> shapes;
    shapes.reserve(rigs.size());
    std::vector<float> phases;
    phases.reserve(states.size());
    for (size_t i=0;i<rigs.size();++i) {
        shapes.push_back(spawnShape(rigs[i],units));
        phases.push_back(float(states[i].phase));
    }
    const auto fleet=network.placeFleet(random,shapes,obstacles,phases);
    std::vector<FleetDriver> drivers;
    drivers.reserve(rigs.size());
    std::vector<FleetActor> actors(rigs.size());
    for (size_t i=0;i<rigs.size();++i) {
        const auto& placement=fleet.placements[i];
        if (!placement.accepted && rigs[i].nativeOffsets) return {};
        auto& driver=drivers.emplace_back(rigs[i],units,placement,states[i]);
        driver.excludedAtRest=!placement.accepted && driver.car.speed==0.f && !network.allowsClass(shapes[i].classIndex);
        auto& actor=actors[i];
        actor.path.fill(driver.car.base);
        actor.halfWidth=shapes[i].halfWidth;
        actor.halfLength=shapes[i].halfLength;
        actor.speed=driver.car.speed;
        // A newly unplaced rig has no traffic footprint until it publishes a plan.
        actor.active=placement.accepted || driver.car.hasTakenStep;
    }

    FleetInteractions interactions(1./units);
    DriveSignalLayers signals;
    std::vector<FleetControl> controls;
    const bool hasServiceAreas=!specialStrips.empty();
    const bool authoredStarts=std::all_of(rigs.begin(),rigs.end(),[](const DriveRig& r){return r.nativeOffsets;});
    const auto workerCount=std::clamp<size_t>(rigs.size()/8,1,std::clamp(std::thread::hardware_concurrency(),1u,8u));
    for (size_t i=0;i<ticks.Count();++i) {
        if (i>0 && !progress(double(i)/ticks.Count())) throw std::runtime_error("Trace cancelled.");
        const TimeValue tick=ticks.At(i);
        if (readSignals) readSignals(tick,kmhPerUnitPerSecond,signals);
        if (readControls) readControls(tick,controls);
        interactions.Rebuild(actors,readSignals?&signals:nullptr,controls);

        // Allocate consecutive draws in scene order before running the independent searches on the frame snapshot.
        for (auto& driver:drivers) {
            for (float& value:driver.jitter) value=random.Rand11();
            advanceRandomState(driver.car,random);
        }
        auto update=[&](size_t worker) {
            const size_t begin=worker*rigs.size()/workerCount;
            const size_t end=(worker+1)*rigs.size()/workerCount;
            bool valid=true;
            for (size_t n=begin;n<end;++n) {
                const auto& rig=rigs[n];
                const auto& shape=shapes[n];
                auto& driver=drivers[n];
                auto& car=driver.car;
                auto input=driverInput(car,rig,shape,driver.rearY,units,kmhPerUnitPerSecond,alignmentBias(car));
                const auto intent=driver.stops.intent(shape.classIndex);
                input.dwelling=driver.stops.dwelling();
                input.reversing=driver.stops.reversing();
                input.stationAdvanceScale=driver.stops.advanceScale(shape.classIndex);
                const Point3 front=Point3(0.f,input.halfLength,0.f)*input.pose;
                const Point3 forward=input.pose.GetRow(1);
                auto project=[&](const Matrix3& pose) { return projectOnRoad(network,pose,input.height); };
                auto sample=[&](const driving::Probe& probe,FleetStopIntent stopIntent) {
                    return driving::detail::combine(sampleRoad(network,input,shape.classIndex,probe,stopIntent),
                        interactions.Query(n,front,forward,probe,input.height));
                };
                auto query=[&](const driving::Probe& probe) {
                    // Collision penalties cannot make an excluded class's advance preferable.
                    if (driver.excludedAtRest) return driving::Sample{-100.,-100.};
                    return sample(probe,intent);
                };
                auto jitter=driver.jitter.begin();
                auto rand11=[&] { return *jitter++; };
                auto* publishedPath=car.hasPlan?&actors[n].path:nullptr;
                const auto decision=driving::decide(input,query,rand11,project,publishedPath);
                if (publishedPath) {
                    actors[n].speed=car.speed;
                    actors[n].active=true;
                }
                if (driver.stops.needsParkingExit(shape.classIndex)) {
                    auto exitQuery=[&](const driving::Probe& probe) { return sample(probe,{}); };
                    auto exitJitter=[&] { return driver.stopRandom.Rand11(); };
                    driver.stops.setParkingExitClear(driving::exitClear(input,.04f*input.wheelbase,exitQuery,exitJitter,project));
                }
                const auto angle=stepVehicle(car,decision,rig,driver.rearY,units,surface,driver.stops.reversing());
                if (hasServiceAreas) {
                    const float travelMetres=(input.speed*physicsStep)*metresPerUnit;
                    driver.stops.step({shape.classIndex,decision.stationRatio,physicsStep,travelMetres,car.speed,
                        2.f/kmhPerUnitPerSecond,float(rig.settings.dwell)},[&] { return driver.stopRandom.Rand01(); });
                }
                if (i==0 && authoredStarts && car.suspension.contacts<rig.suspension.wheelCount) valid=false;
                car.base=project(car.base);
                appendSample(driver.output,car,angle,units,tick);
            }
            return valid;
        };
        std::array<std::future<bool>,7> workers;
        for (size_t n=1;n<workerCount;++n) workers[n-1]=std::async(std::launch::async,update,n);
        bool valid=update(0);
        for (size_t n=1;n<workerCount;++n) valid=workers[n-1].get() && valid;
        if (!valid) return {};
    }

    std::vector<std::shared_ptr<const RigCurves>> outputs;
    outputs.reserve(rigs.size());
    for (size_t i=0;i<rigs.size();++i) {
        auto output=finishTrace(drivers[i].output,rigs[i]);
        if (!output) return {};
        outputs.push_back(std::move(output));
    }
    return outputs;
}
} // namespace ct
