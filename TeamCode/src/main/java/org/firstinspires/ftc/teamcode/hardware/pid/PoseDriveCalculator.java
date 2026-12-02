package org.firstinspires.ftc.teamcode.hardware.pid;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

public final class PoseDriveCalculator {
    private PIDController driveController = new PIDController(0.1, 0, 0.001);
    private PIDController headingController = new PIDController(1.0, 0, 0.01);

    public PoseDriveCalculator setPidControllers(
            PIDController drive, PIDController heading) {
        driveController = drive;
        headingController = heading;
        return this;
    }

    public DrivePowers pid(Pose robotPose, Pose target) {
        double drivePower = driveController.calculate(robotPose.distance(target));
        return pid(robotPose, target, drivePower);
    }

    public DrivePowers pid(Pose robotPose, Pose target, double targetPower) {
        double headingError = Angle.normalizeSigned(
                robotPose.heading() - target.heading());
        double rotatePower = headingController.calculate(headingError);

        return calculatePowers(robotPose, target, targetPower, rotatePower);
    }

    public DrivePowers pidNoHeading(Pose robotPose, Pose target) {
        double drivePower = driveController.calculate(robotPose.distance(target));
        return pidNoHeading(robotPose, target, drivePower);
    }

    public DrivePowers pidNoHeading(Pose robotPose, Pose target, double targetPower) {
        return calculatePowers(robotPose, target, targetPower, 0.0);
    }

    private static DrivePowers calculatePowers(
            Pose robotPose, Pose target, double drivePower, double rotatePower) {
        double dx = target.x() - robotPose.x();
        double dy = target.y() - robotPose.y();
        double turn = -Math.max(-1.0, Math.min(1.0, rotatePower));

        if (dx == 0.0 && dy == 0.0) {
            return new DrivePowers(0.0, 0.0, turn);
        }

        double relativeAngle = Math.atan2(dy, dx) - robotPose.heading();
        double forward = drivePower * Math.cos(relativeAngle);
        double strafe = drivePower * Math.sin(relativeAngle);

        double translationScale = Math.max(
                1.0, Math.max(Math.abs(forward), Math.abs(strafe)));

        return new DrivePowers(
                forward / translationScale,
                strafe / translationScale,
                turn);
    }
}