package org.firstinspires.ftc.teamcode.competition;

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
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.hardware.pid.PoseDriveCalculator;
import org.firstinspires.ftc.teamcode.robot.RobotAutonomous;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import dev.frozenmilk.dairy.mercurial.environments.Reference;
import dev.frozenmilk.dairy.mercurial.ftc.MercurialFTC;
import dev.frozenmilk.dairy.mercurial.processes.Fiber;

@Config
public class Auto {
    public static final MercurialFTC.RegisterableProgram redAuto = auto(Alliance.RED, HiveTargetSide.Right)
            .withName("Red Solo Auto")
            .withGroup("Competition");

    public static final MercurialFTC.RegisterableProgram blueAuto = auto(Alliance.BLUE, HiveTargetSide.Right)
            .withName("Blue Solo Auto")
            .withGroup("Competition");

    public static double transferTargetVelocity = 2000;
    public static double shootingTolerance = 50;//ticks per second
    public static double turretToleranceRad = Math.toRadians(5);

    public static PoseFactory poseFactory = PoseFactory.degrees();
    public static Pose startPose = poseFactory.of(7, 14, -90);
    public static Pose path1point1 = poseFactory.of(28, 95, 90);
    public static Pose path1point2 = poseFactory.of(46.75, 122, 90);

    private static Telemetry.Item poseTelemetry;
    private static Telemetry.Item velocityTelemetry;

    public static MercurialFTC.RegisterableProgram auto(Alliance alliance, HiveTargetSide startSide) {
        return MercurialFTC.autonomous(ctx -> {
            RobotAutonomous r = new RobotAutonomous(ctx, startSide, alliance);
            ctx.telemetry().addData("Alliance", alliance);

            poseTelemetry = ctx.telemetry().addData("Drivetrain/Pose", "unknown");
            velocityTelemetry = ctx.telemetry().addData("Drivetrain/Velocity", "unknown");

            loop(
                    sequence(
                            exec(() -> poseTelemetry.setValue(r.localizer.pose())),
                            exec(() -> velocityTelemetry.setValue(r.localizer.velocity()))
                    )
            ).spawnable().spawnLink();

            //reset pose & turret & encoder
            Fiber<Object> calibration = expression((scope, _self) -> {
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
            if (!ctx.inLoop()) return null;

            expression((scope, self) -> {
                scope.run(await.<Object>expect().bind(() -> calibration));
                Reference.B shotActive = scope.b(() -> false);

                return exec(() -> {
                        r.shooter.lutStatic(r.hiveSideHelper.getSide());
                        r.turret.setTrackingMode(false);
                }).then(parallel(
                        pathing(r, shotActive),
                        shooterVelocityLoop(r, shotActive)
                ));
            }).spawnable().spawnLink();

            ctx.dropToScheduler();
            return null;
        });
    }

    private static Builder<?> pathing(RobotAutonomous r, Reference.B shotActive) {
        return sequence(
                // Tip 1
                shoot(r, shotActive),

                // Tip 2: Intake and shoot first volley
                exec(() -> r.hiveSideHelper.setSide(HiveTargetSide.Left)),
                exec(() -> r.intake.fixedPower(0.8)),
                waitFor.bind(seconds(0.5)),
                exec(() -> r.drivetrain.pid(new Pose(
                        startPose.x(), 0, startPose.heading()
                ), 0.5)),
                waitFor.bind(seconds(0.3)),
                waitUntil(() -> r.localizer.velocity().linSpeed() < 2),
                r.drivetrain.followPathSync(() -> buildPath1(r.localizer.pose()), true),
                exec(() -> r.flowerWedge.setDown()),
                race(shoot(r, shotActive)),

                // Tip 2: Intake and shoot second volley
                exec(() -> r.drivetrain.pid(new Pose(
                        path1point2.x(), 150, path1point2.heading()
                ), 0.3)),
                waitFor.bind(seconds(2)),
                shoot(r, shotActive)
        );
    }

    private static Builder<?> shooterVelocityLoop(RobotAutonomous r, Reference.B shotActive) {
        return loop(exec(() -> {
            boolean useDefaultVelocity = !shotActive.get()
                    && r.ballCounter.totalBalls() <= 1
                    && !r.transferGate.openPosition;

            r.shooter.setUseDefaultVelocity(useDefaultVelocity);
        }));
    }

    private static Builder<?> shoot(RobotAutonomous r, Reference.B shotActive) {
        return sequence(
                exec(() -> shotActive.set(true)),
                waitUntil(() -> r.shooter.isAtShootingTargetVelocity(shootingTolerance)),
                exec(() -> r.transferGate.setOpen()),
                waitFor.bind(seconds(0.1)),
                exec(() -> {
                    r.transfer.fixedVelocity(transferTargetVelocity);
                    r.intake.fixedPower(1);
                }),
                race(
                        waitFor.bind(seconds(0.5)),
                        waitUntil(() -> r.ballCounter.noBalls())
                ),
                exec(() -> {
                    r.transfer.off();
                    r.intake.off();
                    shotActive.set(false);
                })
        );
    }

    private static Path buildPath1(Pose currentPose) {
        return Paths.path(
                Paths.line(currentPose, path1point1).linear(startPose, path1point1),
                Paths.line(path1point1, path1point2).constant(path1point1)
        );
    }
}
