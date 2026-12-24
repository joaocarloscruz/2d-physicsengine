#ifndef FIXED_STEP_RUNNER_H
#define FIXED_STEP_RUNNER_H

#include <cstdint>
#include <functional>

namespace PhysicsEngine {

class World;

struct FixedStepResult {
    std::uint32_t stepsPerformed = 0;
    double simulatedTime = 0.0;
    double remainingTime = 0.0;
    double interpolationAlpha = 0.0;
};

class FixedStepRunner {
public:
    explicit FixedStepRunner(World& world);

    FixedStepResult advance(double elapsedTime);
    void reset();
    // Called before every step that advance takes, with its duration: the
    // place for game rules that must run once per step (input, characters,
    // moving platforms). An empty function removes it.
    void setBeforeStep(std::function<void(float)> callback);

    double getAccumulatedTime() const;
    std::uint64_t getTotalStepCount() const;

private:
    World& world;
    double accumulatedTime = 0.0;
    std::uint64_t totalStepCount = 0;
    bool advancing = false;
    std::function<void(float)> beforeStep;
};

}

#endif // FIXED_STEP_RUNNER_H
