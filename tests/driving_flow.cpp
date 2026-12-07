#include "driving.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace {
constexpr CtPoint forward{0,1,0};
constexpr double laneWidth=3.6;
constexpr unsigned allClasses=CT_CAR|CT_BUS|CT_TRUCK;

struct Fixture {
    std::vector<CtPoint> points;
    std::vector<CtRoad> roads;
    std::vector<CtCross> crosses;
    std::vector<CtControl> controls;
    std::vector<CtVehicle> vehicles;

    void road(double x,double from,double to,double speed=12,unsigned classes=allClasses,bool reverse=false) {
        roads.push_back({unsigned(points.size()),2,1,0,classes,reverse ? CT_ROAD_REVERSE : 0u,
            laneWidth,laneWidth*.5,speed});
        points.push_back({x,from,0});
        points.push_back({x,to,0});
    }

    void circle(double radius) {
        roads.push_back({unsigned(points.size()),128,1,0,allClasses,CT_ROAD_CLOSED,laneWidth,laneWidth*.5,12});
        for (int i=0;i<128;++i) {
            const auto theta=i*2*std::numbers::pi/128;
            points.push_back({radius*std::cos(theta),radius*std::sin(theta),0});
        }
    }

    void seamLoop() {
        points={{0,0,0},{0,20,0},{-20,25,0},{-30,20,0},{-30,-20,0},{-20,-25,0},{0,-20,0}};
        roads.push_back({0,unsigned(points.size()),1,0,allClasses,CT_ROAD_CLOSED,laneWidth,laneWidth*.5,12});
    }

    void vehicle(double x,double y,double speed=15,unsigned type=CT_CAR,double acceleration=3) {
        vehicles.push_back({{x,y,0},forward,4.5,1.8,1.5,acceleration,8,speed,3,type,{},{},0});
    }

    void control(unsigned kind,double x,double y,double length,double width,double value=0) {
        controls.push_back({{x,y,0},forward,length,width,value,24,kind,0,0,0});
    }

    std::vector<std::vector<CtPose>> simulate(double seconds) const {
        std::vector<double> times;
        for (int frame=0;frame<=seconds*25;++frame) times.push_back(frame/25.0);
        const CtScene scene{points.data(),unsigned(points.size()),roads.data(),unsigned(roads.size()),
            crosses.data(),unsigned(crosses.size()),controls.data(),unsigned(controls.size()),
            vehicles.data(),unsigned(vehicles.size()),times.data(),unsigned(times.size()),nullptr,0,7};
        std::vector<CtPose> poses(times.size()*vehicles.size());
        char error[512]{};
        if (ct_simulate(&scene,poses.data(),poses.size(),error,sizeof(error))) throw std::runtime_error(error);
        std::vector<std::vector<CtPose>> result(vehicles.size());
        for (std::size_t i=0;i<poses.size();++i) result[i%vehicles.size()].push_back(poses[i]);
        return result;
    }
};

void check(bool condition,const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void testTruckAcceleration() {
    for (double requested: {.2,2.2,4.4}) {
        Fixture road;
        road.road(0,-50,250,25);
        road.vehicle(0,0,20,CT_TRUCK,requested);
        const auto poses=road.simulate(4).front();
        const double measured=(poses[60].speed-poses[30].speed)/1.2;
        check(std::abs(measured/requested-.813)<.005,"Truck acceleration outside the measured flat-road range");
        check(poses[4].speed<.1*requested,"Truck starts immediately at peak throttle");
    }
}

void testTruckCornerSpeeds() {
    struct Probe { double radius,minimum,maximum; };
    for (const auto probe : {Probe{15.8,.45,.90},Probe{18.8,1.4,2.1},Probe{46.8,4.9,6.1}}) {
        Fixture road;
        road.circle(probe.radius);
        road.vehicle(probe.radius,0,7.5,CT_TRUCK,2.2);
        road.vehicles[0].wheelbase=4.435;
        road.vehicles[0].maneuverability=17./3.6;
        const auto poses=road.simulate(12).front();
        double mean=0;
        for (size_t sample=175;sample<275;++sample) mean+=poses[sample].speed/100.;
        std::printf("Truck on radius %.1f m reached %.2f m/s\n",probe.radius,mean);
        check(mean>=probe.minimum && mean<=probe.maximum,"Truck turn speed outside original flat-road measurements");
        if (probe.radius>40) {
            road.vehicles[0].maneuverability=1./3.6;
            const auto limited=road.simulate(12).front();
            double slow=0;
            for (size_t sample=175;sample<275;++sample) slow+=limited[sample].speed/100.;
            check(slow>.52 && slow<.77,"A low Maneuver setting must slow a truck on a broad bend");
        }
    }
}

double peak(const std::vector<CtPose>& poses,double from,double to) {
    double speed=-1;
    for (const auto& p:poses) if (p.position.y>from && p.position.y<to) speed=std::max(speed,p.speed);
    check(speed>=0,"Vehicle did not reach the measurement interval");
    return speed;
}

void testShiftedRoadDirection() {
    for (const int direction : {-1,1}) {
        Fixture fixture;
        fixture.road(0,-100,100,12,allClasses,direction < 0);
        fixture.roads[0].width=5.8;
        fixture.roads[0].shift=4.2;
        // A northbound spline shifts west. The first forward lane is half a width east of it.
        constexpr double expectedX=-1.3;
        fixture.vehicle(expectedX,0);
        fixture.vehicles[0].forward={0,double(direction),0};
        const auto poses=fixture.simulate(3).front();
        for (const CtPose& pose : poses)
            check(std::abs(pose.position.x-expectedX)<.01,"Traffic departed from the displayed lane");
        check(poses.back().position.y*direction>4,"Reverse did not change travel along the lane");
    }
}

void testMerge() {
    Fixture fixture;
    fixture.road(0,-50,30);
    fixture.road(3.5,-50,170);
    fixture.vehicle(0,-20);
    const auto car=fixture.simulate(16)[0].back();
    check(car.position.x>3.4 && car.position.y>105,"Car did not continue from the ending lane");
    check(car.distance>125,"Lane change did not preserve cumulative distance");
    fixture.roads.back().classes=CT_BUS;
    const auto restricted=fixture.simulate(16)[0].back();
    check(std::abs(restricted.position.x)<.01 && restricted.position.y<30,"Car entered a bus-only lane");
    fixture.vehicles[0].vehicleClass=CT_BUS;
    check(fixture.simulate(16)[0].back().position.y>105,"Bus did not use the bus-only continuation");
    fixture.vehicles[0].vehicleClass=CT_CAR;
    fixture.roads.back().classes=allClasses;
    fixture.points[2].x=fixture.points[3].x=6;
    check(fixture.simulate(16)[0].back().position.y<30,"Car crossed a gap between unconnected roads");
    fixture.points[2].x=fixture.points[3].x=3.5;
    fixture.roads.back().flags=CT_ROAD_REVERSE;
    fixture.roads.back().shift=laneWidth*.5;
    check(fixture.simulate(16)[0].back().position.y<30,"Car changed lane into oncoming traffic");
    fixture.roads.back().flags=0;
    fixture.roads.back().shift=laneWidth*.5-3.5;
    fixture.points[2].x=fixture.points[3].x=0;
    const auto copied=fixture.simulate(16)[0];
    check(std::any_of(copied.begin(),copied.end(),[](const CtPose& p){return p.position.x>3.4 && p.position.y<24;}) &&
        copied.back().position.y>90,"Car did not merge before the shifted spline ended");
    std::printf("Merge reached %.2f m, restricted car stopped at %.2f m\n",car.position.y,restricted.position.y);
}

void testPassing() {
    Fixture fixture;
    fixture.road(0,-50,300);
    fixture.road(3.5,-100,300);
    fixture.vehicle(0,0,2);
    fixture.vehicle(0,-15);
    auto poses=fixture.simulate(12);
    check(poses[1].back().position.x>3.4 && poses[1].back().position.y>poses[0].back().position.y+50,
        "Fast follower did not pass the slow leader in the adjacent lane");
    const auto unblocked=poses[1].back().position.y;
    fixture.vehicle(3.5,-29,22,CT_CAR,7);
    poses=fixture.simulate(12);
    bool changed=false;
    for (std::size_t i=0;i<poses[1].size();++i) {
        const auto follower=poses[1][i].position, adjacent=poses[2][i].position;
        if (follower.x>.4) {
            check(adjacent.y>follower.y+4.5,"Passing car pulled into a closing rear vehicle's gap");
            changed=true;
        }
    }
    check(changed,"Passing did not resume after the rear vehicle cleared the lane");
    fixture.vehicles.resize(2);
    fixture.control(CT_SIGNAL,1.75,22,1,8);
    poses=fixture.simulate(22);
    check(poses[0].back().position.y<22 && poses[1].back().position.y<22,"Car bypassed a red signal while passing");
    fixture.controls.clear();
    fixture.vehicles.erase(fixture.vehicles.begin());
    fixture.control(CT_OBSTACLE,0,26,1.5,1.2);
    poses=fixture.simulate(16);
    check(poses[0].back().position.x>3.4 && poses[0].back().position.y>90,"Car did not drive around the obstacle");
    std::printf("Unblocked pass reached %.2f m in 12 s\n",unblocked);
}

void testClosedLanes() {
    Fixture fixture;
    fixture.circle(48);
    fixture.circle(51.5);
    fixture.vehicle(48,6,2);
    fixture.vehicle(48,-6);
    const auto poses=fixture.simulate(65);
    std::printf("Closed loop pass travelled %.2f m, radius %.2f m\n",poses[1].back().distance,
        std::hypot(poses[1].back().position.x,poses[1].back().position.y));
    check(poses[1].back().distance>2*std::numbers::pi*51.5,"Passing vehicle did not continue around the closed loop");
    check(std::hypot(poses[1].back().position.x,poses[1].back().position.y)>51.3,"Passing vehicle did not reach the outside loop");
}

void testClosedSeamPlacement() {
    Fixture fixture;
    fixture.seamLoop();
    for (const int direction : {1,-1}) {
        fixture.roads[0].flags=CT_ROAD_CLOSED|(direction<0 ? CT_ROAD_REVERSE : 0u);
        fixture.roads[0].shift=laneWidth*.5;
        fixture.vehicles.clear();
        fixture.vehicle(0,0,8,CT_TRUCK);
        fixture.vehicles[0].forward={0,double(direction),0};
        fixture.vehicles[0].length=7.6;
        for (const double offset : {-.12,0.0,.12,4.0}) {
            fixture.vehicles[0].position.y=offset*direction;
            const auto poses=fixture.simulate(4)[0];
            check(std::hypot(poses.front().position.x,poses.front().position.y-offset*direction)<.001,
                "Truck did not preserve its start on or beside the closing seam");
            check(poses.back().position.y*direction>10,"Truck did not drive away from its authored position");
        }
        fixture.vehicles[0].position.y=0;
        const auto poses=fixture.simulate(65)[0];
        int laps=0;
        for (std::size_t i=1;i<poses.size();++i) {
            const auto before=poses[i-1].position, after=poses[i].position;
            check(std::hypot(after.x-before.x,after.y-before.y)<.33,"Truck jumped across the closing seam");
            if (std::abs(after.x)<.001 && before.y*direction<0 && after.y*direction>=0) {
                check(poses[i].speed>7,"Truck braked when it crossed the seam");
                ++laps;
            }
        }
        check(laps>=2,"Truck did not make repeated laps through the seam");
        std::printf("Closed seam direction %+d, launch at %.3f m, %d laps without braking for seam\n",direction,
            poses.front().position.y,laps);
    }

    fixture.roads.clear();
    fixture.points.clear();
    fixture.vehicles.clear();
    fixture.road(0,3,100);
    fixture.vehicle(0,4,8,CT_TRUCK);
    fixture.vehicles[0].length=7.6;
    const auto poses=fixture.simulate(3)[0];
    check(poses.front().position.y>=6.8,"A true road entrance no longer keeps the initial rear axle on the road");
}

void testClosedSeamTraffic() {
    Fixture fixture;
    fixture.seamLoop();
    fixture.vehicle(0,3.3,0,CT_TRUCK);
    fixture.vehicle(0,-7,8,CT_TRUCK);
    for (auto& v:fixture.vehicles) v.length=7.6;
    auto traffic=fixture.simulate(12);
    check(std::abs(traffic[0].back().position.y-3.3)<.001,"Stationary truck moved");
    const auto follower=traffic[1].back().position.y;
    check(follower>-7 && follower<-5.0,"Follower crossed the seam without keeping its gap");

    fixture.vehicles.erase(fixture.vehicles.begin());
    fixture.vehicles[0].position.y=-13;
    fixture.control(CT_SIGNAL,0,1.5,.9,3.5);
    auto poses=fixture.simulate(12)[0];
    check(poses.back().position.y>-6 && poses.back().position.y<-2.9 && poses.back().speed<.1,
        "Red signal after the seam did not stop the truck before it reached the seam");
    fixture.controls[0].greenMask=0xffffff;
    poses=fixture.simulate(12)[0];
    check(poses.back().distance>35,"Truck did not pass the signal when green");

    fixture.controls.clear();
    fixture.control(CT_SPEED_LIMIT,0,0,14,3.5,2);
    poses=fixture.simulate(15)[0];
    check(std::abs(peak(poses,-3,3)-2)<.01,"Speed limit changed across the seam");

    fixture.crosses.push_back({unsigned(fixture.points.size()),2,0,3});
    fixture.points.push_back({-6,12,0});
    fixture.points.push_back({6,12,0});
    fixture.controls.clear();
    fixture.control(CT_SIGNAL,0,12,1,3.5);
    fixture.vehicles[0].position.y=0;
    poses=fixture.simulate(15)[0];
    check(std::hypot(poses.front().position.x,poses.front().position.y)<.001,"Cross elsewhere moved the authored seam launch");
    check(poses.back().position.y>1 && poses.back().position.y<10 && poses.back().speed<.1,
        "Truck bypassed a real junction's red signal");
    fixture.controls[0].greenMask=0xffffff;
    poses=fixture.simulate(65)[0];
    check(poses.back().distance>290,"Truck did not make repeated laps through the real junction");
    double crossingSpeed=-1;
    for (const auto& p:poses) if (std::abs(p.position.x)<.03 && p.position.y>11 && p.position.y<13)
        crossingSpeed=std::max(crossingSpeed,p.speed);
    check(std::abs(crossingSpeed-3)<.03,"Truck did not respect the real intersection's speed limit");

    fixture.points[fixture.points.size()-2].y=fixture.points.back().y=0;
    fixture.controls[0].position.y=0;
    fixture.controls[0].greenMask=0;
    fixture.vehicles[0].position.y=-13;
    poses=fixture.simulate(15)[0];
    check(poses.back().position.y>-10 && poses.back().position.y<-3 && poses.back().speed<.1,
        "Red signal in a true intersection at the authored seam was bypassed");
    fixture.controls[0].greenMask=0xffffff;
    poses=fixture.simulate(65)[0];
    check(poses.back().distance>290,"Truck did not make repeated laps through the real intersection at the seam");
    std::printf("Seam follower stopped at %.2f m; real intersection capped at %.2f m/s\n",follower,crossingSpeed);
}

void testWheelbaseSteering() {
    Fixture fixture;
    fixture.circle(48);
    fixture.vehicle(0,48,8,CT_TRUCK);
    auto& vehicle=fixture.vehicles[0];
    vehicle.forward={-1,0,0};
    vehicle.length=9;
    const auto fallback=fixture.simulate(3)[0];
    const auto turn=std::find_if(fallback.begin(),fallback.end(),[](const CtPose& p){
        return p.speed>1 && std::abs(p.steering)>.04 && std::abs(p.steering)<.4;
    });
    check(turn!=fallback.end(),"Wheelbase fixture did not reach a turn");
    const auto sample=std::size_t(turn-fallback.begin());

    constexpr double axleY[3]={2.6,-1.4,-3.0};
    for (const int axles : {2,3}) {
        vehicle.wheelbase=ct_axle_wheelbase(axleY,axles);
        const auto expected=axles==2 ? 4.0 : 4.8;
        check(std::abs(vehicle.wheelbase-expected)<1e-9,"Wrong front-to-rear axle span");
        const auto actual=fixture.simulate(3)[0][sample];
        const auto expectedSteering=std::atan(std::tan(turn->steering)*expected/(.63*vehicle.length));
        check(std::abs(actual.steering-expectedSteering)<1e-9,"Steering did not use the authored wheelbase");
        check(actual.distance==turn->distance && actual.speed==turn->speed,"Wheelbase affected longitudinal motion");
        std::printf("%d axles, wheelbase %.2f m, turn %.4f rad (estimated fallback %.4f rad)\n",
            axles,vehicle.wheelbase,actual.steering,turn->steering);
    }
    vehicle.wheelbase=std::numeric_limits<double>::quiet_NaN();
    check(fixture.simulate(3)[0][sample].steering==turn->steering,"Invalid wheelbase did not use the fallback");
}

void testLimiters() {
    Fixture fixture;
    fixture.road(0,-30,180,2);
    fixture.vehicle(0,-20,8);
    fixture.control(CT_SPEED_LIMIT,0,55,60,3.8,10);
    fixture.control(CT_SPEED_LIMIT,0,55,20,3.8,4);
    fixture.control(CT_SPEED_LIMIT,0,110,60,3.8,10);
    auto poses=fixture.simulate(90)[0];
    const auto before=peak(poses,0,20), higher=peak(poses,32,36), nested=peak(poses,47,63);
    const auto continuous=peak(poses,81,83), after=peak(poses,145,170);
    check(std::abs(before-2)<.01 && std::abs(after-2)<.01,"Road speed did not resume outside the helper");
    check(std::abs(higher-8)<.01 && std::abs(continuous-8)<.01,"Higher or overlapping limits did not preserve the vehicle speed cap");
    check(std::abs(nested-4)<.01,"Lower overlapping limit did not take precedence");

    fixture.controls.clear();
    fixture.control(CT_SPEED_LIMIT,0,55,30,3.8,1);
    poses=fixture.simulate(110)[0];
    const auto lower=peak(poses,41,69);
    check(std::abs(lower-1)<.01,"Lower limit did not override the road speed");

    fixture.roads[0].speed=15;
    fixture.controls[0].value=18;
    fixture.crosses.push_back({unsigned(fixture.points.size()),2,CT_TURN_LEFT|CT_TURN_RIGHT,3});
    fixture.points.push_back({-10,55,0});
    fixture.points.push_back({10,55,0});
    poses=fixture.simulate(35)[0];
    const auto crossing=peak(poses,53,57);
    check(std::abs(crossing-3)<.03,"Higher speed limit bypassed the intersection speed");
    std::printf("Speed in m/s before %.2f, higher %.2f, nested %.2f, overlapping %.2f, after %.2f, lower %.2f, crossing %.2f\n",
        before,higher,nested,continuous,after,lower,crossing);
}

void testParkingAngles() {
    for (const int side : {-1,1}) for (const int sign : {-1,1}) {
        Fixture fixture;
        fixture.road(0,-30,180);
        fixture.vehicle(0,0);
        fixture.control(CT_PARKING,4.0*side,27,7,3,sign*std::numbers::pi/4);
        const auto poses=fixture.simulate(30)[0];
        const auto parked=std::find_if(poses.begin(),poses.end(),[](const CtPose& p){return p.state==CT_PARKED;});
        check(parked!=poses.end(),"Car did not enter the angled parking bay");
        check(std::abs(parked->position.x-4*side)<.03,"Car did not park at the bay centre");
        const auto angle=std::atan2(parked->forward.x,parked->forward.y)*180/std::numbers::pi;
        std::printf("Parking curb %+d, access angle %+d deg, parked heading %+.2f deg\n",side,45*sign,angle);
        check(std::abs(angle-45*side*sign)<4,"Parking angle did not keep its sign relative to the curb");
        const auto departing=std::find_if(parked+1,poses.end(),[](const CtPose& p){return p.state==CT_DRIVING;});
        check(departing!=poses.end() && departing->forward.x*side*sign>.55,
            "Departure did not start at the signed parking alignment");
        check(std::abs(poses.back().position.x)<.03 && poses.back().position.y>100,"Car did not rejoin the road after parking");
    }
}
}

int main() {
    try {
        testShiftedRoadDirection();
        testMerge();
        testPassing();
        testClosedLanes();
        testClosedSeamPlacement();
        testClosedSeamTraffic();
        testWheelbaseSteering();
        testTruckAcceleration();
        testTruckCornerSpeeds();
        testLimiters();
        testParkingAngles();
    } catch (const std::exception& e) {
        std::fprintf(stderr,"%s\n",e.what());
        return 1;
    }
    return 0;
}
