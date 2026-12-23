#include "pid.hpp"
#include "util.hpp"
#include <vector>

namespace lemlib {
PID::PID(float kP, float kI, float kD, float windupRange, bool signFlipReset)
    : kP(kP),
      kI(kI),
      kD(kD),
      windupRange(windupRange),
      signFlipReset(signFlipReset) {}

float PID::update(const float error) {
    // calculate integral
    integral += error;
    if (sgn(error) != sgn((prevError)) && signFlipReset) integral = 0;
    if (fabs(error) > windupRange && windupRange != 0) integral = 0;

    // calculate derivative
    const float derivative = error - prevError;
    prevError = error;

    // calculate output
    return error * kP + integral * kI + derivative * kD;
}

std::pmr::vector<float> PID::decideConstants(float error, std::pmr::unordered_map<float, std::pmr::vector<float>>& customConstants) {
    if (customConstants.empty()) return std::pmr::vector<float>{kP, kI, kD, windupRange};
    float bottomBound = 0;
    float topBound = 360;
    for (const auto& pair : customConstants) {
        float threshold = pair.first;

        if (threshold <= error && threshold > bottomBound) {
            bottomBound = threshold;
        }
        if(threshold >= error && threshold < topBound) {
            topBound = threshold;
        }
    }
    if (bottomBound == 0) return customConstants[topBound];
    if (topBound == 360) return customConstants[bottomBound];
    if (bottomBound == topBound) return customConstants[bottomBound]; // exactly on a table entry, avoid 0/0

    // straight line between the two closest entries. The windup range is not blended
    const std::pmr::vector<float>& bottom = customConstants[bottomBound];
    const std::pmr::vector<float>& top = customConstants[topBound];
    const float t = (error - bottomBound) / (topBound - bottomBound);
    std::pmr::vector<float> constants = bottom;
    for (size_t i = 0; i < bottom.size() && i < top.size(); i++) {
        if (i != 3) constants[i] = bottom[i] + (top[i] - bottom[i]) * t;
    }
    return constants;
}

void PID::reset() {
    integral = 0;
    prevError = 0;
}
} // namespace lemlib