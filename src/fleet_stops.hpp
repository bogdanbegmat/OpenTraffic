#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace ct {

struct FleetStopIntent {
    bool busStop{};
    bool parking{};
};

struct FleetStopStep {
    unsigned classIndex; // Car 0, bus 1, truck 2.
    float stationRatio;
    float seconds;
    float travelMetres; // Signed chassis travel during this step.
    float speed;
    float twoKmhSpeed; // Same units as speed.
    float dwellSeconds;
};

class FleetStops {
public:
    FleetStopIntent intent(unsigned classIndex) const {
        return {classIndex == 1 && metresSinceStop_ > 50.,
                classIndex == 0 && metresSinceStop_ > 50.};
    }

    bool dwelling() const { return remainingTime_ > 0.; }
    bool reversing() const { return reversing_; }
    bool needsParkingExit(unsigned classIndex) const {
        return classIndex == 0 && metresSinceStop_ < 6.;
    }
    void setParkingExitClear(bool clear) { reversing_ = !clear; }

    float advanceScale(unsigned classIndex) const {
        if (classIndex != 0 || metresSinceStop_ < 50.) return 1.f;
        const auto weight = float(std::max(0., average(0)));
        return 1.f - .8f * std::sqrt(std::sqrt(weight));
    }

    template<class Random01>
    bool step(const FleetStopStep& value, Random01&& random01) {
        history_.front() = std::isfinite(value.stationRatio) ? value.stationRatio : 0.f;
        const double recent = average(0);
        const double older = average(historyWindow);
        std::copy_backward(history_.begin(), history_.end() - 1, history_.end());

        if (dwelling()) {
            remainingTime_ -= value.seconds;
            if (!dwelling() && value.classIndex == 0) reversing_ = true;
        }
        metresSinceStop_ += value.travelMetres;
        if (value.classIndex > 1 || metresSinceStop_ < 50. ||
            !(recent > .9 || (recent > .5 && (older > recent || value.speed < value.twoKmhSpeed))))
            return false;

        remainingTime_ = double((random01() + .5f) * value.dwellSeconds);
        metresSinceStop_ = 0.;
        if (!dwelling() && value.classIndex == 0) reversing_ = true;
        return true;
    }

private:
    static constexpr int historyWindow = 20;

    double average(int from) const {
        double sum = 0.;
        for (auto index = from; index < from + historyWindow; ++index)
            sum += history_[index];
        return sum * .05;
    }

    std::array<float, 2 * historyWindow> history_{};
    double metresSinceStop_{100.};
    double remainingTime_{-1.};
    bool reversing_{};
};

} // namespace ct
