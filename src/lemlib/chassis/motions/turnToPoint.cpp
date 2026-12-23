#include <cmath>
#include <vector>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"

void lemlib::Chassis::turnToPoint(float x, float y, int timeout, TurnToPointParams params, bool async) {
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

    // pick the gains only now, once any previous motion has finished, so the angle is up to date
    Pose pose = getPose();
    pose.theta = (params.forwards) ? fmod(pose.theta, 360) : fmod(pose.theta - 180, 360);
    float deltaX = x - pose.x;
    float deltaY = y - pose.y;
    float targetTheta = fmod(radToDeg(M_PI_2 - atan2(deltaY, deltaX)), 360);
    printf("\nTarget theta: %f\n", targetTheta);
    float tempError =  fabs(angleError(targetTheta, pose.theta, false));
    std::pmr::vector<float> decidedConstants = tempError > 40 ? angularPID.decideConstants(tempError, customAngularConstants) : angularU40PID.decideConstants(tempError, customAngularConstants);
    bool customPID = params.angularConstants[0] != 0 || params.angularConstants[1] != 0 || params.angularConstants[2] != 0 || params.angularConstants[3] != 0;
    PID tempAngularPID = customPID ? PID(params.angularConstants[0], params.angularConstants[1], params.angularConstants[2], params.angularConstants[3], true) : ((params.decidePID || !customAngularConstants.empty()) ? PID(decidedConstants[0], decidedConstants[1], decidedConstants[2], decidedConstants[3], true) : (tempError > 40 ? angularPID : angularU40PID));
    ExitCondition tempLarge = tempError > 40 ? angularLargeExit : angularU40LargeExit;
    ControllerSettings tempAngularSettings = tempError > 40 ? angularSettings : angularU40Settings;

    // optional 5th constant: extra power that gets the robot moving again if it stops just short of (or past) the
    // target. Not used when chaining motions with minSpeed.
    float push = 0;
    if (customPID) push = params.angularConstants.size() > 4 ? params.angularConstants[4] : 0;
    else if (decidedConstants.size() > 4) push = decidedConstants[4];
    if (params.minSpeed != 0) push = 0;
    // keep correcting until slightly inside the small error range, so the robot is still in range once it rests
    const float pushTolerance = tempAngularSettings.smallError * 0.8;
    ExitCondition tempSmall = push != 0 ? ExitCondition(pushTolerance, tempAngularSettings.smallErrorTimeout) : (tempError > 40 ? angularSmallExit : angularU40SmallExit);
    float lastDeltaTheta = 0;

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
    while (!timer.isDone() && (push != 0 || !tempLarge.getExit()) && !tempSmall.getExit() && this->motionRunning) {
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
        // only push when close to the target and almost stopped (under 15 degrees per second)
        if (fabs(deltaTheta) > pushTolerance && fabs(deltaTheta) < 15 && fabs(deltaTheta - lastDeltaTheta) < 0.15)
            motorPower += sgn(deltaTheta) * push;
        lastDeltaTheta = deltaTheta;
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