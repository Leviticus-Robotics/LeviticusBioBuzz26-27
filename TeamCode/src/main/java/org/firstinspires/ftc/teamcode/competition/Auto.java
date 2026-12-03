package org.firstinspires.ftc.teamcode.competition;

import static org.firstinspires.ftc.teamcode.util.Option.*;

import static org.firstinspires.ftc.teamcode.constants.Constants.CENTER_TO_BACK_INCH;
import static org.firstinspires.ftc.teamcode.constants.Constants.CENTER_TO_SIDE_INCH;
import static org.firstinspires.ftc.teamcode.constants.Constants.GAME_FIELD_LENGTH_INCH;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.*;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuation.Builder;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.robot.RobotAutonomous;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.competition.TeleOpManual;

import dev.frozenmilk.dairy.mercurial.ftc.MercurialFTC;
import dev.frozenmilk.dairy.mercurial.processes.Fiber;
@Config
public class Auto {
    public static final MercurialFTC.RegisterableProgram redAuto = auto(HiveTargetSide.Right)
            .withName("Red Solo Auto")
            .withGroup("Competition");

    public static final MercurialFTC.RegisterableProgram blueAuto = auto(HiveTargetSide.Right)
            .withName("Blue Solo Auto")
            .withGroup("Competition");

    public static double transferTargetVelocity = 2000;
    public static double shootingTolerance = 50;//ticks per second
    public static double turretToleranceRad = Math.toRadians(5);

    public static PoseFactory poseFactory = PoseFactory.degrees();
    public static Pose startPose = poseFactory.of(38, 7, 180);

    public static Pose path1point1 = poseFactory.of(35, 90, 90);
    public static Pose path1point2 = poseFactory.of(46.75, 118, 90);

    public static Pose path2point1 = poseFactory.of(28, 95, 180);
    public static Pose path2point2 = poseFactory.of(25, 46.75, 180);

    private static Telemetry.Item poseTelemetry;
    private static Telemetry.Item velocityTelemetry;

    public static MercurialFTC.RegisterableProgram auto(HiveTargetSide startSide) {
        return MercurialFTC.autonomous(ctx -> {
            RobotAutonomous r = new RobotAutonomous(ctx, startSide);

            poseTelemetry = ctx.telemetry().addData("Drivetrain/Pose", "unknown");
            velocityTelemetry = ctx.telemetry().addData("Drivetrain/Velocity", "unknown");

            loop(
                    sequence(
                            exec(() -> poseTelemetry.setValue(r.localizer.pose())),
                            exec(() -> velocityTelemetry.setValue(r.localizer.velocity()))
                    )
            ).spawnable().spawnLink();

            //reset pose & turret & encoder & send init voltage to shooter
            Fiber<Object> calibration = expression((scope, _self) -> {
                scope.run(waitFor.bind(seconds(1)));
                scope.runExec(() -> r.localizer.setPose(startPose));
                scope.runExec(()-> r.turret.setRawPosition(Turret.SERVO_CENTER_POSITION + Turret.TURRET_OFFSET_SERVO_DELTA, false));
                scope.run(waitFor.bind(seconds(1)));
                scope.runExec(r.turretEncoder::zeroIncremental);
                scope.runExec(r.turretEncoder::resetFromAbsolute);
                scope.run(waitFor.bind(seconds(1)));
                scope.runExec(() -> r.readyToStart.setValue("Ready"));
                scope.runExec(() -> r.shooter.setInitPulledVoltage(ctx.hardwareMap().voltageSensor.iterator().next().getVoltage()));
                return noop;
            }).spawnable().spawnLink();

            ctx.waitForStart();
            if (!ctx.inLoop()) return null;

            expression((scope, self) -> {
                scope.run(await.<Object>expect().bind(() -> calibration));

                return race(
                        sequence(
                            exec(() -> r.shooterSystem.lutStatic(r.hiveSideHelper.getSide())),
                            pathing(r)
                        ),
                        waitFor.bind(seconds(29))
                );
            }).spawnable().spawnLink();

            ctx.dropToScheduler();
            return TeleOpManual.teleOp(r.localizer.pose(), r.hiveSideHelper.getSide());
        });
    }

    private static Builder<?> pathing(RobotAutonomous r) {
        return sequence(
                // Tip 1
                shoot(r),

                // Tip 2: Intake and shoot first volley
                exec(() -> r.hiveSideHelper.setSide(HiveTargetSide.Left)),
                exec(() -> r.intake.runPowerTillDetection(1)),
                exec(() -> r.transfer.runPowerTillDetection(1)),
                waitFor.bind(seconds(0.5)),
                exec(() -> r.drivetrain.pid(new Pose(
                        0, startPose.y(), startPose.heading()
                ), 0.5)),
                waitFor.bind(seconds(0.6)),
                waitUntil(() -> r.localizer.velocity().linSpeed() < 2),
                r.drivetrain.followPathSync(() -> buildPath1(r.localizer.pose()), true),
                exec(() -> {
                    r.flowerWedge.setDown();
                    r.drivetrain.idle();
                }),
                shoot(r),

                // Tip 2: Intake and shoot second volley
                exec(() -> {
                    r.intake.runPowerTillDetection(1);
                    r.transfer.runPowerTillDetection(1);
                    r.drivetrain.pid(new Pose(
                            path1point2.x(), 150, path1point2.heading()
                    ), 0.3);
                }),
                waitFor.bind(seconds(2)),
                shoot(r),

                // Tip 2: Intake and shoot third volley
                exec(r.flowerWedge::setDown),
                r.drivetrain.followPathSync(() -> buildPath2(r.localizer.pose()), true),
                exec(() -> {
                    r.flowerWedge.setDown();
                    r.drivetrain.idle();
                    r.intake.runPowerTillDetection(1);
                    r.transfer.runPowerTillDetection(1);
                }),
                exec(() -> r.drivetrain.pid(new Pose(
                        0, path2point2.y(), path2point2.heading()
                ), 0.5)),
                waitFor.bind(seconds(0.3)),
                waitUntil(() -> r.localizer.velocity().linSpeed() < 2),
                waitFor.bind(seconds(2)),
                r.drivetrain.followPathSync(() -> buildPath1(r.localizer.pose()), true),
                shoot(r)
        );
    }

    private static Builder<?> shoot(RobotAutonomous r) {
        return sequence(
                exec(r.shooter::trackTargets),
                race(
                        waitUntil(() -> r.shooterSystem.isAtShootingTargetVelocity(shootingTolerance)),
                        waitFor.bind(seconds(3))
                ),
                exec(r.transferGate::setOpen),
                waitFor.bind(seconds(0.1)),
                exec(() -> {
                    r.transfer.fixedPower(1);
                    r.intake.fixedPower(1);
                }),
                race(
                        waitFor.bind(seconds(0.5)),
                        waitUntil(r.ballCounter::noBalls)
                ),
                exec(() -> {
                    r.transfer.off();
                    r.intake.off();
                    r.transferGate.setClosed();
                    r.shooter.fixedVelocity(none(), none());
                })
        );
    }

    private static Path buildPath1(Pose currentPose) {
        return Paths.path(
                Paths.line(currentPose, path1point1).linear(currentPose, path1point1),
                Paths.line(path1point1, path1point2).constant(path1point1)
        );
    }

    private static Path buildPath2(Pose currentPose) {
        return Paths.path(
                Paths.line(currentPose, path2point1).linear(currentPose, path2point1),
                Paths.line(path2point1, path2point2).constant(path2point1)
        );
    }
}
