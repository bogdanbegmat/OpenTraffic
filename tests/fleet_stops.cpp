#include "fleet_stops.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace {

void check(bool condition, const char* message) {
    if (condition) return;
    std::cerr << message << '\n';
    std::exit(1);
}

void busStop() {
    ct::FleetStops state;
    int draws = 0;
    auto sample = [&] { ++draws; return .25f; };
    ct::FleetStopStep step{1, 1.f, .033f, 0.f, 3.f, .55f, 4.f};
    check(state.intent(1).busStop && !state.intent(1).parking, "bus did not seek its stop");
    for (int i = 0; i < 18; ++i)
        check(!state.step(step, sample), "bus stopped below its sustained occupancy threshold");
    check(state.step(step, sample) && state.dwelling() && draws == 1, "bus did not start its dwell");
    check(!state.intent(1).busStop && !state.needsParkingExit(1), "bus dwell reset the wrong state");

    step.stationRatio = 0.f;
    step.seconds = .05f;
    for (int i = 0; i < 40; ++i) state.step(step, sample);
    check(state.dwelling(), "bus dwell ended before its 3 seconds elapsed");
    step.seconds = 1.f;
    step.travelMetres = 1.f;
    state.step(step, sample);
    check(!state.intent(1).busStop, "one metre did not preserve the bus cooldown");
    step.travelMetres = 49.f;
    state.step(step, sample);
    check(!state.dwelling() && !state.reversing() && !state.intent(1).busStop, "bus cooldown boundary is wrong");
    step.travelMetres = .01f;
    state.step(step, sample);
    check(state.intent(1).busStop && draws == 1, "bus missed its next stop or used extra randomness");
}

void parkingExit() {
    ct::FleetStops state;
    auto sample = [] { return 0.f; };
    ct::FleetStopStep step{0, 1.f, .033f, 0.f, .4f, .55f, 2.f};
    check(state.intent(0).parking && !state.intent(0).busStop, "car did not seek parking");
    for (int i = 0; i < 10; ++i)
        check(!state.step(step, sample), "car stopped below half occupancy");
    check(std::abs(state.advanceScale(0) - (1.f - .8f * std::sqrt(std::sqrt(.55f)))) < 1.e-6f,
          "car approach did not use the correct recent station weight");
    check(state.step(step, sample) && state.dwelling() && state.needsParkingExit(0), "slow car did not park");
    state.setParkingExitClear(false);
    check(state.reversing(), "blocked parking exit did not back out");
    state.setParkingExitClear(true);
    check(!state.reversing(), "open parking exit kept reverse enabled");
    step.stationRatio = 0.f;
    step.seconds = 1.f;
    step.travelMetres = -2.f;
    state.step(step, sample);
    check(!state.dwelling() && state.reversing() && state.needsParkingExit(0), "parking dwell did not release into reverse");
    step.travelMetres = 7.f;
    state.step(step, sample);
    check(state.needsParkingExit(0), "backing out lost two metres of signed departure travel");
    step.travelMetres = 1.f;
    state.setParkingExitClear(true);
    state.step(step, sample);
    check(!state.reversing() && !state.needsParkingExit(0), "signed parking clearance was measured incorrectly");
}

void fallingScoreAndDisabledStops() {
    ct::FleetStops state;
    auto sample = [] { return .5f; };
    ct::FleetStopStep step{0, .65f, .033f, 0.f, 3.f, .55f, 0.f};
    for (int i = 0; i < 20; ++i) check(!state.step(step, sample), "car stopped before the approach score fell");
    step.stationRatio = .55f;
    bool stopped = false;
    for (int i = 0; i < 20; ++i) stopped |= state.step(step, sample);
    check(stopped && !state.dwelling(), "zero dwell must release the car immediately");

    ct::FleetStops truck;
    step.classIndex = 2;
    step.stationRatio = 1.f;
    for (int i = 0; i < 40; ++i) check(!truck.step(step, sample), "truck used a bus or parking stop");
    step.classIndex = 1;
    step.stationRatio = std::numeric_limits<float>::quiet_NaN();
    ct::FleetStops noRoad;
    for (int i = 0; i < 40; ++i) check(!noRoad.step(step, sample), "missing road coverage caused a false stop");
}

} // namespace

int main() {
    busStop();
    parkingExit();
    fallingScoreAndDisabledStops();
}
