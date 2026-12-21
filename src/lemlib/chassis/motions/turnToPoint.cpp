#include <cmath>
#include <vector>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"

void lemlib::Chassis::turnToPoint(float x, float y, int timeout, TurnToPointParams params, bool async) {
    Pose pose = getPose();
    pose.theta = (params.forwards) ? fmod(pose.theta, 360) : fmod(pose.theta - 180, 360);
    float deltaX = x - pose.x;
    float deltaY = y - pose.y;
    float targetTheta = fmod(radToDeg(M_PI_2 - atan2(deltaY, deltaX)), 360);
    printf("\nTarget theta: %f\n", targetTheta);
    float tempError =  fabs(angleError(targetTheta, pose.theta, false));
    std::pmr::vector<float> decidedConstants = tempError > 100 ? angularO100PID.decideConstants(tempError, customConstants) : (tempError > 40 ? angularPID.decideConstants(tempError, customConstants) : angularU40PID.decideConstants(tempError, customConstants));
    bool customPID = params.PIDConstants[0] != 0 || params.PIDConstants[1] != 0 || params.PIDConstants[2] != 0 || params.PIDConstants[3] != 0;
    PID tempAngularPID = customPID ? PID(params.PIDConstants[0], params.PIDConstants[1], params.PIDConstants[2], params.PIDConstants[3], true) : (params.decidePID ? PID(decidedConstants[0], decidedConstants[1], decidedConstants[2], decidedConstants[3], true) : (tempError > 100 ? angularO100PID : (tempError > 40 ? angularPID : angularU40PID)));
    ExitCondition tempSmall = tempError > 100 ? angularO100SmallExit : (tempError > 40 ? angularSmallExit : angularU40SmallExit);
    ExitCondition tempLarge = tempError > 100 ? angularO100LargeExit : (tempError > 40 ? angularLargeExit : angularU40LargeExit);
    ControllerSettings tempAngularSettings = tempError > 100 ? angularO100Settings : (tempError > 40 ? angularSettings : angularU40Settings);



    params.minSpeed = std::abs(params.minSpeed);
    this->requestMotionStart();
    // were all motions cancelled?
    if (!this->motionRunning) return;
    // if the function is async, run it in a new task
    if (async) {
        pros::Task task([&]() { turnToPoint(x, y, timeout, params, false); });
        this->endMotion();
        pros::delay(10); // delay to give the task time to start
        return;
    }
    float deltaTheta;
    float motorPower;
    float prevMotorPower = 0;
    float startTheta = getPose().theta;
    bool settling = false;
    std::optional<float> prevRawDeltaTheta = std::nullopt;
    std::optional<float> prevDeltaTheta = std::nullopt;
    std::uint8_t compState = pros::competition::get_status();
    distTraveled = 0;
    Timer timer(timeout);
    tempLarge.reset();
    tempSmall.reset();
    tempAngularPID.reset();

    // main loop
    while (!timer.isDone() && !tempLarge.getExit() && !tempSmall.getExit() && this->motionRunning) {
        // update variables
        Pose pose = getPose();
        pose.theta = (params.forwards) ? fmod(pose.theta, 360) : fmod(pose.theta - 180, 360);

        // update completion vars
        distTraveled = fabs(angleError(pose.theta, startTheta, false));

        deltaX = x - pose.x;
        deltaY = y - pose.y;
        targetTheta = fmod(radToDeg(M_PI_2 - atan2(deltaY, deltaX)), 360);

        // check if settling
        const float rawDeltaTheta = angleError(targetTheta, pose.theta, false);
        if (prevRawDeltaTheta == std::nullopt) prevRawDeltaTheta = rawDeltaTheta;
        if (sgn(rawDeltaTheta) != sgn(prevRawDeltaTheta)) settling = true;
        prevRawDeltaTheta = rawDeltaTheta;

        // calculate deltaTheta
        if (settling) deltaTheta = angleError(targetTheta, pose.theta, false);
        else deltaTheta = angleError(targetTheta, pose.theta, false, params.direction);
        if (prevDeltaTheta == std::nullopt) prevDeltaTheta = deltaTheta;

        // motion chaining
        if (params.minSpeed != 0 && fabs(deltaTheta) < params.earlyExitRange) break;
        if (params.minSpeed != 0 && sgn(deltaTheta) != sgn(prevDeltaTheta)) break;

        // calculate the speed
        motorPower = tempAngularPID.update(deltaTheta);
        tempLarge.update(deltaTheta);
        tempSmall.update(deltaTheta);

        // cap the speed
        if (motorPower > params.maxSpeed) motorPower = params.maxSpeed;
        else if (motorPower < -params.maxSpeed) motorPower = -params.maxSpeed;
        if (fabs(deltaTheta) > 20) motorPower = slew(motorPower, prevMotorPower, tempAngularSettings.slew);
        if (motorPower < 0 && motorPower > -params.minSpeed) motorPower = -params.minSpeed;
        else if (motorPower > 0 && motorPower < params.minSpeed) motorPower = params.minSpeed;
        prevMotorPower = motorPower;

        infoSink()->debug("Turn Motor Power: {} ", motorPower);

        // move the drivetrain
        drivetrain.leftMotors->move(motorPower);
        drivetrain.rightMotors->move(-motorPower);

        pros::delay(10);
    }

    int time_passed = timer.getTimePassed();
    // stop the drivetrain
    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    printf("\n\nTurn to point time: %i, timeout: %i", time_passed, timeout);
    printf("\nTarget theta final: %f", targetTheta);
    printf("\nX: %f, Y: %f, Theta: %f", getPose().x, getPose().y, getPose().theta);
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
    this->endMotion();
}