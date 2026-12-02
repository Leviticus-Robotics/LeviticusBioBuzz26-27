package org.firstinspires.ftc.teamcode.competition;

import static org.firstinspires.ftc.teamcode.constants.Constants.CENTER_TO_BACK_INCH;
import static org.firstinspires.ftc.teamcode.constants.Constants.CENTER_TO_SIDE_INCH;
import static org.firstinspires.ftc.teamcode.constants.Constants.GAME_FIELD_LENGTH_INCH;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.*;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuation.Builder;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.hardware.pid.PoseDriveCalculator;
import org.firstinspires.ftc.teamcode.robot.RobotAutonomous;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import dev.frozenmilk.dairy.mercurial.environments.Reference;
import dev.frozenmilk.dairy.mercurial.ftc.MercurialFTC;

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
    public static Pose startPose = new Pose(7, 14, Math.toRadians(-90));

    private static Telemetry.Item poseTelemetry;
    private static Telemetry.Item velocityTelemetry;

    public static MercurialFTC.RegisterableProgram auto(Alliance alliance, HiveTargetSide startSide) {
        return MercurialFTC.autonomous(ctx -> {
            RobotAutonomous r = new RobotAutonomous(ctx, startSide, alliance);

            poseTelemetry = ctx.telemetry().addData("Drivetrain/Pose", "unknown");
            velocityTelemetry = ctx.telemetry().addData("Drivetrain/Velocity", "unknown");

            loop(
                    sequence(
                            exec(() -> poseTelemetry.setValue(r.localizer.pose())),
                            exec(() -> velocityTelemetry.setValue(r.localizer.velocity()))
                    )
            ).spawnable().spawnLink();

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

                return exec(() -> {
                        r.shooter.lutStatic(alliance, r.hiveSideHelper.getSide());
                        r.turret.setTrackingMode(false);
                }).then(parallel(
                        pathing(r, shotRequested),
                        shooterVelocityLoop(r, shotRequested)
                ));
            }).spawnable().spawnLink();

            ctx.dropToScheduler();
            return null;
        });
    }

    private static Builder<?> pathing(RobotAutonomous r, Reference.B shotRequested) {
        return sequence(
                shoot(r, shotRequested),
                exec(() -> r.intake.fixedPower(0.8)),
                waitFor.bind(seconds(0.5)),
                exec(() -> r.drivetrain.pid(new Pose(
                        startPose.x(), 0, startPose.heading()
                ), 0.5)),
                waitFor.bind(seconds(0.3)),
                waitUntil(() -> r.localizer.velocity().linSpeed() < 2),
                exec(() -> r.drivetrain.idle())
        );
    }

    private static Builder<?> shooterVelocityLoop(RobotAutonomous r, Reference.B shotRequested) {
        return loop(exec(() -> {
            boolean useDefaultVelocity = !shotRequested.get()
                    && r.ballCounter.totalBalls() <= 1
                    && !r.transferGate.openPosition;

            r.shooter.setUseDefaultVelocity(useDefaultVelocity);
        }));
    }

    private static Builder<?> shoot(RobotAutonomous r, Reference.B shotRequested) {
        return sequence(
                exec(() -> shotRequested.set(true)),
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
                })
        );
    }
}
