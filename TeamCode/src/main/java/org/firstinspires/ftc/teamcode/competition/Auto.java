package org.firstinspires.ftc.teamcode.competition;

import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.*;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuation.Builder;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.hardware.pid.PoseDriveCalculator;
import org.firstinspires.ftc.teamcode.robot.RobotAutonomous;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import dev.frozenmilk.dairy.mercurial.environments.Reference;
import dev.frozenmilk.dairy.mercurial.ftc.MercurialFTC;

@Config
public class Auto {

    public static double transferTargetVelocity = 2000;
    public static double shootingTolerance = 50;//ticks per second
    public static double turretToleranceRad = Math.toRadians(5);
    public static MercurialFTC.RegisterableProgram auto(Pose startPose, Alliance alliance, HiveTargetSide startSide) {
        return MercurialFTC.autonomous(ctx -> {
            RobotAutonomous r = new RobotAutonomous(ctx, startSide, alliance);

            //reset pose & turret & encoder
            expression((scope, _self) -> {
                scope.run(waitFor.bind(seconds(1.5)));
                scope.runExec(() -> r.localizer.setPose(startPose));
                scope.runExec(()-> r.turret.setRawPosition(Turret.SERVO_CENTER_POSITION + Turret.TURRET_OFFSET_SERVO_DELTA, false));
                scope.run(waitFor.bind(seconds(2)));
                scope.runExec(() -> r.turretEncoder.zeroIncremental());
                scope.runExec(() -> r.turretEncoder.resetFromAbsolute());
                scope.runExec(() -> r.shooter.setUseDefaultVelocity(false));
                scope.run(waitFor.bind(seconds(1.5)));
                scope.runExec(() -> r.readyToStart.setValue("Ready"));
                return noop;
            }).spawnable().spawnLink();

            ctx.waitForStart();

            expression((scope, self) -> {
                Reference.B shotRequested = scope.b(() -> false);
                Reference.B gateOpenCommanded = scope.b(() -> false);
                Reference.B feedStarted = scope.b(() -> false);

                return deadline(
                        autoRoute(r, shotRequested),
                        shooterVelocityLoop(r, shotRequested),
                        feedingLoop(r, shotRequested, gateOpenCommanded, feedStarted)
                );
            }).spawnable().spawnLink();

            ctx.dropToScheduler();
            return null;
        });
    }

    private static Builder<?> autoRoute(
            RobotAutonomous r, Reference.B shotRequested) {
        PoseDriveCalculator calculator = new PoseDriveCalculator();
        PoseFactory poses = PoseFactory.degrees();
        Pose startPose = poses.of(7, 14, -90);

        return sequence(
                exec(() -> shotRequested.set(true)),
                waitUntil(() -> r.ballCounter.totalBalls() == 0),
                exec(() -> r.drivetrain.pid(new Pose(startPose.x(), 0), 0.5)),
                waitUntil(() -> r.localizer.velocity().linSpeed() < 5)
        );
    }

    private static Builder<?> shooterVelocityLoop(
            RobotAutonomous r, Reference.B shotRequested) {
        return loop(exec(() -> {
            boolean useDefaultVelocity = !shotRequested.get()
                    && r.ballCounter.totalBalls() <= 1
                    && !r.transferGate.openPosition;

            r.shooter.setUseDefaultVelocity(useDefaultVelocity);
        }));
    }

    private static Builder<?> feedingLoop(
            RobotAutonomous r,
            Reference.B shotRequested,
            Reference.B gateOpenCommanded,
            Reference.B feedStarted) {
        return loop(sequence(
                ifThen(
                        () -> shotRequested.get()
                                && !gateOpenCommanded.get()
                                && !feedStarted.get()
                                && r.shooter.isAtShootingTargetVelocity(shootingTolerance)
                                && r.turret.isAtAngle(turretToleranceRad)
                                && r.shooter.isValidShootPosition(r.hiveSideHelper.getSide()),
                        exec(() -> {
                            gateOpenCommanded.set(true);
                            r.transferGate.setOpen();
                        }).then(waitFor.bind(seconds(0.20)))
                ),
                ifThen(
                        () -> shotRequested.get()
                                && gateOpenCommanded.get()
                                && !feedStarted.get(),
                        exec(() -> {
                            feedStarted.set(true);
                            r.transfer.fixedVelocity(transferTargetVelocity);
                            r.intake.fixedPower(1);
                        })
                )
        ));
    }
}
