#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"

void lemlib::Chassis::moveToPoint(float x, float y, int timeout, MoveToPointParams params, bool async) {
    params.earlyExitRange = fabs(params.earlyExitRange);
    this->requestMotionStart();
    // were all motions cancelled?
    if (!this->motionRunning) return;
    // if the function is async, run it in a new task
    if (async) {
        pros::Task task([&]() { moveToPoint(x, y, timeout, params, false); });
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
    float tempError =  fabs(angleError(targetTheta, pose.theta, false));
    float lateralError = fabs(pose.distance(Pose(x, y)));
    std::pmr::vector<float> decidedConstants = tempError > 40 ? angularPID.decideConstants(tempError, customAngularConstants) : angularU40PID.decideConstants(tempError, customAngularConstants);
    bool customPID = params.angularConstants[0] != 0 || params.angularConstants[1] != 0 || params.angularConstants[2] != 0 || params.angularConstants[3] != 0;
    PID tempAngularPID = customPID ? PID(params.angularConstants[0], params.angularConstants[1], params.angularConstants[2], params.angularConstants[3], true) : ((params.decidePID || !customAngularConstants.empty()) ? PID(decidedConstants[0], decidedConstants[1], decidedConstants[2], decidedConstants[3], true) : (tempError > 40 ? angularPID : angularU40PID));
    ControllerSettings tempAngularSettings = tempError > 40 ? angularSettings : angularU40Settings;

    std::pmr::vector<float> decidedLateralConstants = lateralPID.decideConstants(lateralError, customLateralConstants);

    bool customLateralPID =
        params.lateralConstants[0] != 0 ||
        params.lateralConstants[1] != 0 ||
        params.lateralConstants[2] != 0 ||
        params.lateralConstants[3] != 0;

    PID tempLateralPID =
        customLateralPID
            ? PID(
                params.lateralConstants[0],
                params.lateralConstants[1],
                params.lateralConstants[2],
                params.lateralConstants[3],
                false
            )
            : (params.decidePID
                ? PID(
                    decidedLateralConstants[0],
                    decidedLateralConstants[1],
                    decidedLateralConstants[2],
                    decidedLateralConstants[3],
                    false
                )
                : lateralPID);

    // reset PIDs and exit conditions
    tempLateralPID.reset();
    lateralLargeExit.reset();
    lateralSmallExit.reset();
    tempAngularPID.reset();

    // initialize vars used between iterations
    Pose lastPose = getPose();
    distTraveled = 0;
    Timer timer(timeout);
    bool close = false;
    float prevLateralOut = 0; // previous lateral power
    float prevAngularOut = 0; // previous angular power
    const int compState = pros::competition::get_status();
    std::optional<bool> prevSide = std::nullopt;

    // calculate target pose in standard form
    Pose target(x, y);
    target.theta = lastPose.angle(target);

    // main loop
    while (!timer.isDone() && ((!lateralSmallExit.getExit() && !lateralLargeExit.getExit()) || !close) &&
           this->motionRunning) {
        // update position
        const Pose pose = getPose(true, true);

        // update distance traveled
        distTraveled += pose.distance(lastPose);
        lastPose = pose;

        // calculate distance to the target point
        const float distTarget = pose.distance(target);

        // check if the robot is close enough to the target to start settling
        if (distTarget < 7.5 && close == false) {
            close = true;
            params.maxSpeed = fmax(fabs(prevLateralOut), 60);
        }

        // motion chaining
        const bool side =
            (pose.y - target.y) * -sin(target.theta) <= (pose.x - target.x) * cos(target.theta) + params.earlyExitRange;
        if (prevSide == std::nullopt) prevSide = side;
        const bool sameSide = side == prevSide;
        // exit if close
        if (!sameSide && params.minSpeed != 0) break;
        prevSide = side;

        // calculate error
        const float adjustedRobotTheta = params.forwards ? pose.theta : pose.theta + M_PI;
        const float angularError = angleError(adjustedRobotTheta, pose.angle(target));
        float lateralError = pose.distance(target) * cos(angleError(pose.theta, pose.angle(target)));

        // update exit conditions
        lateralSmallExit.update(lateralError);
        lateralLargeExit.update(lateralError);

        // get output from PIDs
        float lateralOut = tempLateralPID.update(lateralError);
        float angularOut = tempAngularPID.update(radToDeg(angularError));
        if (close) angularOut = 0;

        // apply restrictions on angular speed
        angularOut = std::clamp(angularOut, -params.maxAngularSpeed, params.maxAngularSpeed);
        angularOut = slew(angularOut, prevAngularOut, tempAngularSettings.slew);

        // apply restrictions on lateral speed
        lateralOut = std::clamp(lateralOut, -params.maxSpeed, params.maxSpeed);
        // constrain lateral output by max accel
        // but not for decelerating, since that would interfere with settling
        if (!close) lateralOut = slew(lateralOut, prevLateralOut, lateralSettings.slew);

        // prevent moving in the wrong direction
        if (params.forwards && !close) lateralOut = std::fmax(lateralOut, 0);
        else if (!params.forwards && !close) lateralOut = std::fmin(lateralOut, 0);

        // constrain lateral output by the minimum speed
        if (params.forwards && lateralOut < fabs(params.minSpeed) && lateralOut > 0) lateralOut = fabs(params.minSpeed);
        if (!params.forwards && -lateralOut < fabs(params.minSpeed) && lateralOut < 0)
            lateralOut = -fabs(params.minSpeed);

        // update previous output
        prevAngularOut = angularOut;
        prevLateralOut = lateralOut;

        infoSink()->debug("Angular Out: {}, Lateral Out: {}", angularOut, lateralOut);

        // ratio the speeds to respect the max speed
        float leftPower = lateralOut + angularOut;
        float rightPower = lateralOut - angularOut;
        const float ratio = std::max(std::fabs(leftPower), std::fabs(rightPower)) / params.maxSpeed;
        if (ratio > 1) {
            leftPower /= ratio;
            rightPower /= ratio;
        }

        // move the drivetrain
        drivetrain.leftMotors->move(leftPower);
        drivetrain.rightMotors->move(rightPower);

        // delay to save resources
        pros::delay(10);
    }
    int time_passed = timer.getTimePassed();

    // stop the drivetrain
    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    printf("\n\nMove To Point time: %i, timeout: %i", time_passed, timeout);
    printf("\nX: %f, Y: %f, Theta: %f", getPose().x, getPose().y, getPose().theta);
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
    this->endMotion();
}

void lemlib::Chassis::moveDistance(float dist, int timeout, MoveToPointParams params, bool async) {
    params.earlyExitRange = fabs(params.earlyExitRange);
    std::pmr::vector<float> decidedLateralConstants = lateralPID.decideConstants(dist, customLateralConstants);

    bool customLateralPID =
        params.lateralConstants[0] != 0 ||
        params.lateralConstants[1] != 0 ||
        params.lateralConstants[2] != 0 ||
        params.lateralConstants[3] != 0;

    PID tempLateralPID =
        customLateralPID
            ? PID(
                params.lateralConstants[0],
                params.lateralConstants[1],
                params.lateralConstants[2],
                params.lateralConstants[3],
                false
            )
            : (params.decidePID
                ? PID(
                    decidedLateralConstants[0],
                    decidedLateralConstants[1],
                    decidedLateralConstants[2],
                    decidedLateralConstants[3],
                    false
                )
                : lateralPID);

    this->requestMotionStart();
    // were all motions cancelled?
    if (!this->motionRunning) return;
    // if the function is async, run it in a new task
    if (async) {
        pros::Task task([&]() { moveDistance(dist, timeout, params, false); });
        this->endMotion();
        pros::delay(10); // delay to give the task time to start
        return;
    }

    // reset PIDs and exit conditions
    tempLateralPID.reset();
    lateralLargeExit.reset();
    lateralSmallExit.reset();

    // initialize vars used between iterations
    Pose lastPose = getPose();
    distTraveled = 0;
    Timer timer(timeout);
    bool close = false;
    float prevLateralOut = 0; // previous lateral power
    const int compState = pros::competition::get_status();
    std::optional<bool> prevSide = std::nullopt;

    Pose target(lastPose.x + dist * sin(degToRad(lastPose.theta)),
                 lastPose.y + dist * cos(degToRad(lastPose.theta)));
    target.theta = lastPose.angle(target);
    printf("\n\n Target?: %f, %f", target.x, target.y);

    // main loop
    while (!timer.isDone() && ((!lateralSmallExit.getExit() && !lateralLargeExit.getExit()) || !close) &&
           this->motionRunning) {
        // update position
        const Pose pose = getPose(true, true);

        // update distance traveled
        distTraveled += pose.distance(lastPose);
        lastPose = pose;

        // calculate distance to the target point
        const float distTarget = pose.distance(target);

        // motion chaining
        const bool side =
            (pose.y - target.y) * -sin(target.theta) <= (pose.x - target.x) * cos(target.theta) + params.earlyExitRange;
        if (prevSide == std::nullopt) prevSide = side;
        const bool sameSide = side == prevSide;
        // exit if close
        if (!sameSide && params.minSpeed != 0) break;
        prevSide = side;

        // check if the robot is close enough to the target to start settling
        if (distTarget < 7.5 && close == false) {
            close = true;
            params.maxSpeed = fmax(fabs(prevLateralOut), 60);
        }

        // calculate error
        const float adjustedRobotTheta = params.forwards ? pose.theta : pose.theta + M_PI;
        float lateralError = pose.distance(target) * cos(angleError(pose.theta, pose.angle(target)));


        // update exit conditions
        lateralSmallExit.update(lateralError);
        lateralLargeExit.update(lateralError);

        // get output from PIDs
        float lateralOut = tempLateralPID.update(lateralError);

        // apply restrictions on lateral speed
        lateralOut = std::clamp(lateralOut, -params.maxSpeed, params.maxSpeed);
        // constrain lateral output by max accel
        // but not for decelerating, since that would interfere with settling
        if (!close) lateralOut = slew(lateralOut, prevLateralOut, lateralSettings.slew);

        // prevent moving in the wrong direction
        if (params.forwards && !close) lateralOut = std::fmax(lateralOut, 0);
        else if (!params.forwards && !close) lateralOut = std::fmin(lateralOut, 0);

        // constrain lateral output by the minimum speed
        if (params.forwards && lateralOut < fabs(params.minSpeed) && lateralOut > 0) lateralOut = fabs(params.minSpeed);
        if (!params.forwards && -lateralOut < fabs(params.minSpeed) && lateralOut < 0)
            lateralOut = -fabs(params.minSpeed);

        // update previous output
        prevLateralOut = lateralOut;

        infoSink()->debug("Lateral Out: {}", lateralOut);

        // ratio the speeds to respect the max speed
        float leftPower = lateralOut;
        float rightPower = lateralOut;
        const float ratio = std::max(std::fabs(leftPower), std::fabs(rightPower)) / params.maxSpeed;
        if (ratio > 1) {
            leftPower /= ratio;
            rightPower /= ratio;
        }

        // move the drivetrain
        drivetrain.leftMotors->move(leftPower);
        drivetrain.rightMotors->move(rightPower);
        // delay to save resources
        pros::delay(10);
    }
    int time_passed =  timer.getTimePassed();

    // stop the drivetrain
    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);

    printf("\nMove Distance: %i, timeout: %i", time_passed, timeout);
    printf("\nX: %f, Y: %f, Theta: %f", getPose().x, getPose().y, getPose().theta);
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
    this->endMotion();
}