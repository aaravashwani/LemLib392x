#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"

void lemlib::Chassis::swingToPoint(float x, float y, DriveSide lockedSide, int timeout, SwingToPointParams params,
                                   bool async) {
    params.minSpeed = fabs(params.minSpeed);
    this->requestMotionStart();
    // were all motions cancelled?
    if (!this->motionRunning) return;
    // if the function is async, run it in a new task
    if (async) {
        pros::Task task([&]() { swingToPoint(x, y, lockedSide, timeout, params, false); });
        this->endMotion();
        pros::delay(10); // delay to give the task time to start
        return;
    }

    // pick the gains only now, once any previous motion has finished, so the angle is up to date
    const Pose startPose = getPose();
    const float startTarget = radToDeg(M_PI_2 - atan2(y - startPose.y, x - startPose.x));
    const float tempError =
        fabs(angleError(startTarget, params.forwards ? startPose.theta : startPose.theta - 180, false));
    // uses the angle table if there is one, otherwise the default angular constants
    const std::pmr::vector<float> decidedConstants = angularPID.decideConstants(tempError, customAngularConstants);
    PID tempAngularPID(decidedConstants[0], decidedConstants[1], decidedConstants[2], decidedConstants[3], true);

    // optional 5th constant: extra power that finishes a turn which stopped outside the small error range. Not used
    // when chaining motions with minSpeed. See turnToHeading
    const float push = decidedConstants.size() > 4 && params.minSpeed == 0 ? decidedConstants[4] : 0;
    const float pushTolerance = angularSettings.smallError * 0.8;
    ExitCondition tempSmall =
        push != 0 ? ExitCondition(pushTolerance, angularSettings.smallErrorTimeout) : angularSmallExit;
    float lastDeltaTheta = 0;

    float targetTheta;
    float deltaX, deltaY, deltaTheta;
    float motorPower;
    float prevMotorPower = 0;
    float startTheta = getPose().theta;
    bool settling = false;
    std::optional<float> prevRawDeltaTheta = std::nullopt;
    std::optional<float> prevDeltaTheta = std::nullopt;
    std::uint8_t compState = pros::competition::get_status();
    distTraveled = 0;
    Timer timer(timeout);
    angularLargeExit.reset();
    tempSmall.reset();
    tempAngularPID.reset();
    // get original braking mode of that side of the drivetrain so we can set it back to it after this motion ends
    pros::MotorBrake brakeMode = (lockedSide == DriveSide::LEFT)
                                     ? this->drivetrain.leftMotors->get_brake_mode_all().at(0)
                                     : this->drivetrain.rightMotors->get_brake_mode_all().at(0);
    // set brake mode of the locked side to hold
    if (lockedSide == DriveSide::LEFT) this->drivetrain.leftMotors->set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    else this->drivetrain.rightMotors->set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

    // main loop
    while (!timer.isDone() && (push != 0 || !angularLargeExit.getExit()) && !tempSmall.getExit() && this->motionRunning) {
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
        angularLargeExit.update(deltaTheta);
        tempSmall.update(deltaTheta);

        // cap the speed
        if (motorPower > params.maxSpeed) motorPower = params.maxSpeed;
        else if (motorPower < -params.maxSpeed) motorPower = -params.maxSpeed;
        if (fabs(deltaTheta) > 20) motorPower = slew(motorPower, prevMotorPower, angularSettings.slew);
        if (motorPower < 0 && motorPower > -params.minSpeed) motorPower = -params.minSpeed;
        else if (motorPower > 0 && motorPower < params.minSpeed) motorPower = params.minSpeed;
        prevMotorPower = motorPower;

        infoSink()->debug("Turn Motor Power: {} ", motorPower);

        // move the drivetrain
        if (lockedSide == DriveSide::LEFT) {
            drivetrain.rightMotors->move(-motorPower);
            drivetrain.leftMotors->brake();
        } else {
            drivetrain.leftMotors->move(motorPower);
            drivetrain.rightMotors->brake();
        }

        pros::delay(10);
    }

    // set the brake mode of the locked side of the drivetrain to its
    // original value
    if (lockedSide == DriveSide::LEFT) this->drivetrain.leftMotors->set_brake_mode_all(brakeMode);
    else this->drivetrain.rightMotors->set_brake_mode_all(brakeMode);
    // stop the drivetrain
    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
    this->endMotion();
}