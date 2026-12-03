package org.firstinspires.ftc.teamcode.competition;

import static org.firstinspires.ftc.teamcode.util.Option.*;

import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.exec;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.expression;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.ifThen;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.loop;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.noop;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.race;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.seconds;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.sequence;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.waitFor;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.waitUntil;
import static org.firstinspires.ftc.teamcode.constants.Constants.*;

import android.hardware.Sensor;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.Constants;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.helper.AngleHelper;
import org.firstinspires.ftc.teamcode.helper.BallCounter;
import org.firstinspires.ftc.teamcode.helper.SensorEvent;
import org.firstinspires.ftc.teamcode.localization.mercurial.MercurialLocalizer;
import org.firstinspires.ftc.teamcode.robot.RobotMain;
import org.firstinspires.ftc.teamcode.sensor.HiveSideHelper;
import org.firstinspires.ftc.teamcode.sensor.IntakeBallSensors;
import org.firstinspires.ftc.teamcode.sensor.TransferSensors;
import org.firstinspires.ftc.teamcode.sensor.TurretEncoder;
import org.firstinspires.ftc.teamcode.sensor.VoltageMonitor;
import org.firstinspires.ftc.teamcode.subsystems.BulkCacheDaemon;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerWedge;
import org.firstinspires.ftc.teamcode.subsystems.GobildaLightOutputs;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSystem;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.TransferGate;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Angle;

import dev.frozenmilk.dairy.mercurial.continuations.Continuation;
import dev.frozenmilk.dairy.mercurial.ftc.GamepadD;
import dev.frozenmilk.dairy.mercurial.ftc.MercurialFTC;
import dev.frozenmilk.dairy.mercurial.processes.EventManager;


@Config
public class TeleOpManual {
    public static final MercurialFTC.RegisterableProgram tele = teleOp(new Pose(CENTER_TO_BACK_INCH, CENTER_TO_SIDE_INCH, Math.toRadians(0)), HiveTargetSide.Right)
            .withName("TeleOp Manual")
            .withGroup("Competition");
    public static double fixedIntakePower = 1;
    public static double fixedTransferPower = 0.5;

    public static double transferTargetVelocity = 2000;
    public static double shootingTolerance = 40;//ticks per second
    public static double turretToleranceRad = Math.toRadians(5);
    public static double turningSensitivityMultiplier = 1.0;

    public static MercurialFTC.RegisterableProgram teleOp(Pose startPose, HiveTargetSide startSide) {

        return MercurialFTC.teleop(ctx -> {
                    Telemetry.Item readyToStart = ctx.telemetry().addData(
                            "Setup", "not yet"
                    );
                    Telemetry.Line instructions1 = ctx.telemetry().addLine(
                            "Left bumper hold: ball shooting");
                    Telemetry.Line instructions2 = ctx.telemetry().addLine(
                            "Right bumper hold: intake");
                    Telemetry.Line instructions3 = ctx.telemetry().addLine(
                            "Right trigger hold: reverse intake");
                    Telemetry.Line instructions4 = ctx.telemetry().addLine(
                            "None: Stop Intake/Transfer/Gate");

                    Telemetry.Line instructions5 = ctx.telemetry().addLine(
                            "Left trigger toggle: Flower");

                    ctx.telemetry().addLine("-------------------------------");

                    RobotMain r = new RobotMain(ctx, startSide);
                    class AssitedShooting{
                        boolean waiting = false;
                        boolean feeding = false;
                        boolean followingShotTargets;
                    }
                    class ManualShooting{
                        boolean waiting = false;
                        boolean feeding = false;
                    }

                    class DriveSettings {
                        boolean fieldCentric = true;
                    }
                    class ResetPose{
                        boolean resetAllowed = false;
                    }
                    AssitedShooting assistedShootingSettings = new AssitedShooting();
                    ManualShooting manualShootingSettings = new ManualShooting();
                    ResetPose resetPose = new ResetPose();

                    DriveSettings driveSettings = new DriveSettings();
                    EventManager.Handler<GamepadD.Delta> drivetrainHandler =
                            GamepadD.gamepad1Handler(event -> {
                                if (event.dpadDownWasPressed()) {
                                    driveSettings.fieldCentric = !driveSettings.fieldCentric;
                                    if (driveSettings.fieldCentric) r.drivetrain.fieldCentric();
                                    else r.drivetrain.robotCentric();
                                }
                                r.drivetrain.sendPowers(
                                        -event.leftStickY(),
                                        -event.leftStickX(),
                                        -event.rightStickX()* turningSensitivityMultiplier);
                                return EventManager.EventHandled.ok();
                            });

                    EventManager.Handler<GamepadD.Delta> intakeTransferHandler =
                            GamepadD.gamepad1Handler(event -> {
                                    if(event.leftBumperWasPressed())//shoots immediantly
                                    {   //reset assisted
                                        assistedShootingSettings.waiting = false;
                                        assistedShootingSettings.feeding = false;
                                        manualShootingSettings.waiting = true;
                                        manualShootingSettings.feeding = false;
                                        r.transferGate.setOpen();
                                        r.intake.fixedPower(0);
                                        r.transfer.fixedPower(0);

                                    }
                                    else if(event.rightBumperWasPressed()) {//intake
                                        assistedShootingSettings.waiting = false;
                                        assistedShootingSettings.feeding = false;
                                        manualShootingSettings.waiting = false;
                                        manualShootingSettings.feeding = false;
                                        r.intake.runPowerTillDetection(fixedIntakePower);
                                        r.transfer.runVelocityTillDetection(transferTargetVelocity);
                                        r.transferGate.setClosed();
                                    } else if(event.rightTriggerPassedOver(0.2)){//reverse intake
                                        assistedShootingSettings.waiting = false;
                                        assistedShootingSettings.feeding = false;
                                        manualShootingSettings.waiting = false;
                                        manualShootingSettings.feeding = false;
                                        r.intake.fixedPower(-1);
                                        r.transfer.fixedPower(-1);
                                        r.transferGate.setOpen();
                                    } else if(event.dpadLeftWasPressed()){//assisted shooting: wait for criteria bfore shooting
                                        assistedShootingSettings.waiting = true;
                                        assistedShootingSettings.feeding = false;
                                        manualShootingSettings.waiting = false;
                                        manualShootingSettings.feeding = false;
                                        r.transferGate.setClosed();
                                        r.intake.fixedPower(0);
                                        r.transfer.fixedPower(0);
                                    }
                                    if(event.leftBumperWasReleased()
                                            || event.rightBumperWasReleased()
                                            || event.rightTriggerPassedUnder(0.2)
                                            || event.dpadLeftWasReleased()
                                    ){
//                                     if(!event.leftBumper() && !event.rightBumper() && !(event.rightTrigger() > 0.2) && !event.dpadLeft()){
                                        assistedShootingSettings.waiting = false;
                                        assistedShootingSettings.feeding = false;
                                        manualShootingSettings.waiting = false;
                                        manualShootingSettings.feeding = false;
                                        r.intake.fixedPower(0);
                                        r.transfer.fixedPower(0);
                                        r.transferGate.setClosed();
                                    }
                                    return EventManager.EventHandled.ok();
                                }
                            );
                    //intake.fixedPower(0);
            //                                        transfer.fixedPower(0);


                    EventManager.Handler<GamepadD.Delta> flowerMechHandler =
                        GamepadD.gamepad1Handler(event -> {
                            if(event.leftTriggerPassedOver(0.5)){
                                if (r.flowerWedge.isDown) r.flowerWedge.setUp();
                                else r.flowerWedge.setDown();
                            }
                            return EventManager.EventHandled.ok();
                        }
                    );

                    EventManager.Handler<GamepadD.Delta> resetPoseHandler =
                            GamepadD.gamepad1Handler(event -> {
                                if(event.squareWasPressed() && resetPose.resetAllowed){
                                    r.localizer.setPose(FAR_LEFT_RESET);
                                } else if(event.triangleWasPressed() && resetPose.resetAllowed){
                                    r.localizer.setPose(FAR_RIGHT_RESET);
                                } else if(event.crossWasPressed() &&  resetPose.resetAllowed){
                                    r.localizer.setPose(CLOSE_LEFT_RESET);
                                } else if(event.circleWasPressed() &&  resetPose.resetAllowed){
                                    r.localizer.setPose(CLOSE_RIGHT_RESET);
                                }
                                return EventManager.EventHandled.ok();
                            }
                    );
                    EventManager.Handler<GamepadD.Delta> resetPoseAllowedHandler =
                            GamepadD.gamepad2Handler(event -> {
                                        if(event.leftBumperWasPressed()){
                                            resetPose.resetAllowed = true;
                                        }
                                        if(event.leftBumperWasReleased()){
                                            resetPose.resetAllowed = false;
                                        }
                                        return EventManager.EventHandled.ok();
                                    }
                            );


                    EventManager.Handler<GamepadD.Delta> turretTrimhandler =
                            GamepadD.gamepad2Handler(event -> {
                                if(event.dpadRightWasPressed()){
                                    r.turret.adjustAimTrimDeg(Turret.AIM_TRIM_STEP_DEG);
                                }
                                if(event.dpadLeftWasPressed()){
                                    r.turret.adjustAimTrimDeg(-Turret.AIM_TRIM_STEP_DEG);
                                }
                                if(event.dpadDownWasPressed()){
                                    r.turret.resetAimTrim();
                                }
                                return EventManager.EventHandled.ok();
                            }
                    );


                    //reset turret start fiber, init turret mechnaism
                    expression((scope, _self) -> {
                        scope.runExec(() -> r.turret.setRawPosition(Turret.SERVO_CENTER_POSITION + Turret.TURRET_OFFSET_SERVO_DELTA, false));
                        scope.run(waitFor.bind(seconds(2)));
                        scope.runExec(() -> r.turretEncoder.zeroIncremental());
                        scope.runExec(() -> r.turretEncoder.resetFromAbsolute());
                        scope.run(waitFor.bind(seconds(3)));
                        scope.runExec(() -> readyToStart.setValue("Ready"));
                        scope.runExec(() -> r.drivetrain.fieldCentric());
                        scope.runExec(() -> r.shooter.setInitPulledVoltage(ctx.hardwareMap().voltageSensor.iterator().next().getVoltage()));
                        return noop;
                    }).spawnable().spawnLink();

                    ctx.waitForStart();


                    //remove telemetry
                    r.shooterSystem.lutStatic(r.hiveSideHelper.getSide());
                    r.shooter.fixedVelocity(none(), none());

                    ctx.telemetry().removeLine(instructions1);
                    ctx.telemetry().removeLine(instructions2);
                    ctx.telemetry().removeLine(instructions3);
                    ctx.telemetry().removeLine(instructions4);
                    ctx.telemetry().removeLine(instructions5);
                    ctx.telemetry().removeItem(readyToStart);






                    ctx.gamepadD().addHandler(intakeTransferHandler);
                    ctx.gamepadD().addHandler(drivetrainHandler);
                    ctx.gamepadD().addHandler(flowerMechHandler);
                    ctx.gamepadD().addHandler(resetPoseHandler);
                    ctx.gamepadD().addHandler(resetPoseAllowedHandler);
                    ctx.gamepadD().addHandler(turretTrimhandler);

                    loop(
                            sequence(
                                ifThen(
                                        ()-> r.localizer.pose().y() >= GAME_FIELD_LENGTH_INCH / 2.0,
                                        exec(() -> r.hiveSideHelper.setSide(HiveTargetSide.Left)),
                                        exec(()-> r.hiveSideHelper.setSide(HiveTargetSide.Right))
                                ),
                                waitFor.bind(seconds(0.10))
                            )
                    ).spawnable().spawnLink();



                   loop(
                           sequence(
                                   exec(() -> {
                                       boolean shouldFollow = assistedShootingSettings.waiting
                                               || r.ballCounter.totalBalls() > 1
                                               || r.transferGate.openPosition;
                                       if (shouldFollow != assistedShootingSettings.followingShotTargets) {
                                           if (shouldFollow) r.shooter.trackTargets();
                                           else r.shooter.fixedVelocity(none(), none());
                                           assistedShootingSettings.followingShotTargets = shouldFollow;
                                       }
                                   }),
                                   ifThen(
                                            ()-> assistedShootingSettings.waiting
                                                && !assistedShootingSettings.feeding
                                                && r.shooterSystem.isAtShootingTargetVelocity(shootingTolerance),
//                                                && turret.isAtAngle(turretToleranceRad),
//                                                && shooterSystem.isValidShootPosition(hiveSideHelper.getSide()),
                                            exec(()->{
                                                assistedShootingSettings.feeding = true;
                                               r.transferGate.setOpen();
                                               r.intake.fixedPower(1);
                                               r.transfer.fixedPower(1);
                                            }
                                   )
//                                   waitFor.bind(seconds(0.10))
                           )
                   )).spawnable().spawnLink();

                   //handles the manual shooting
                    loop(
                            //handles the shooter default velocity to turn off default if more than 1 ball, doing assisted shooting, or open gate
                            ifThen(
                                    ()-> manualShootingSettings.waiting && !manualShootingSettings.feeding,
//                                    sequence(
//                                            waitFor.bind(seconds(0.2)),
//                                            ifThen(
//                                                    () -> manualShootingSettings.waiting,
                                                    exec(()-> {
                                                        manualShootingSettings.feeding = true;
                                                        r.transfer.fixedPower(1);
                                                        r.intake.fixedPower(1);
                                                    })
//                                            )
//                                    )
                            )
                    ).spawnable().spawnLink();


                    //update telemetry
                    loop(
                            sequence(
                                    exec(()-> r.withinShootingToleranceTelemetry.setValue(r.shooterSystem.isAtShootingTargetVelocity(shootingTolerance))),
                                    exec(()-> r.withinTurretToleranceTelemetry.setValue(r.turret.isAtAngle(turretToleranceRad))),
                                    exec(()-> r.validShootPositionTelemetry.setValue(r.shooterSystem.isValidShootPosition(r.hiveSideHelper.getSide()))),
                                    exec(() -> r.distanceFromGoal.setValue(r.shooterSystem.getDistanceFromGoal())),
                                    exec(()-> r.shooterVelocity.setValue(r.shooter.getVelocity())),
                                    exec(()-> r.shooterTargetVelocity.setValue(r.shooterSystem.getShootingTargetVelocity())),
                                    exec(()-> r.pollDurationTelemetry.setValue(ctx.scheduler().getPollDurationSeconds())),
                                    exec(()-> r.averageFiberTimeTelemetry.setValue(ctx.scheduler().getAverageFiberDurationSeconds())),
                                    exec(() -> FtcDashboard.getInstance().getTelemetry().addData("shooter vel", r.shooter.getVelocity())),
                                    exec(() -> FtcDashboard.getInstance().getTelemetry().addData("transfer vel", r.transfer.getVelocity())),
                                    exec(() -> FtcDashboard.getInstance().getTelemetry().addData("shooter velocity setpoint", r.shooter.getCurrentTargetVelocity())),

                                    exec(() -> FtcDashboard.getInstance().getTelemetry().update())
//                                    waitFor.bind(seconds(0.20))
                            )

                    ).spawnable().spawnLink();



                    ctx.dropToScheduler();
                    return null;

                }


        );
    }

    private static Continuation.Builder<?> shoot(RobotMain r) {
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


}
