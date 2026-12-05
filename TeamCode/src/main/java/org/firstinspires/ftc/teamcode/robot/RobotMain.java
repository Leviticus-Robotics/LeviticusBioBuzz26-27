package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.Constants;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.helper.AngleHelper;
import org.firstinspires.ftc.teamcode.helper.BallCounter;
import org.firstinspires.ftc.teamcode.helper.SensorEvent;
import org.firstinspires.ftc.teamcode.localization.mercurial.MercurialLocalizer;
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

import dev.frozenmilk.dairy.mercurial.continuations.Continuation;
import dev.frozenmilk.dairy.mercurial.ftc.Context;
import dev.frozenmilk.dairy.mercurial.processes.EventManager;

public class RobotMain {

    public final Drivetrain drivetrain;
    public final VoltageMonitor voltageMonitor;
    public final MercurialLocalizer localizer;
    public final Turret turret;
    public final TurretEncoder turretEncoder;
    public final Shooter shooter;
    public final ShooterSystem shooterSystem;
    public final Intake intake;
    public final Transfer transfer;
    public final TransferGate transferGate;
    public final TransferSensors transferSensors;
    public final IntakeBallSensors intakeSensors;
    public final FlowerWedge flowerWedge;
    public final HiveSideHelper hiveSideHelper;
    public final GobildaLightOutputs leds;
    public final BulkCacheDaemon bulkCacheDaemon;
    public final BallCounter ballCounter;

    public final Telemetry.Item readyToStart;
    public Telemetry.Item transfer1DetectedTelemetry;
    public Telemetry.Item transfer2DetectedTelemetry;
    public Telemetry.Item intake1DetectedTelemetry;
    public Telemetry.Item intake2DetectedTelemetry;
    public Telemetry.Item ballCounterTelemetry;
    public Telemetry.Item poseTelemetry;
    public Telemetry.Item bulkCacheTelemetry;
    public Telemetry.Item hiveTargetSideTelemetry;
    public Telemetry.Item distanceFromGoal;
    public Telemetry.Item shooterVelocity;
    public Telemetry.Item shooterTargetVelocity;
    public Telemetry.Item withinShootingToleranceTelemetry;
    public Telemetry.Item withinTurretToleranceTelemetry;
    public Telemetry.Item validShootPositionTelemetry;
    public Telemetry.Item pollDurationTelemetry;
    public Telemetry.Item averageFiberTimeTelemetry;
    public Context ctx;
    public RobotMain(Context ctx, HiveTargetSide startSide){
        this.ctx = ctx;
        drivetrain = new Drivetrain(ctx);
        voltageMonitor = new VoltageMonitor(ctx);
        localizer = Constants.createLocalizer(ctx.hardwareMap());
        turret = new Turret(ctx, false);
        turretEncoder = new TurretEncoder(ctx);
        shooter = new Shooter(ctx);
        shooterSystem = new ShooterSystem(shooter, turret);
        intake = new Intake(ctx);
        transfer = new Transfer(ctx);
        transferGate = new TransferGate(ctx);
        transferSensors = new TransferSensors(ctx);
        intakeSensors = new IntakeBallSensors(ctx);
        ballCounter = new BallCounter(intake, transfer);
        hiveSideHelper = new HiveSideHelper(startSide);
        bulkCacheDaemon = new BulkCacheDaemon(ctx);
        flowerWedge = new FlowerWedge(ctx);
        leds = new GobildaLightOutputs(ctx);

        readyToStart = ctx.telemetry().addData(
                "Setup", "not yet"
        );

        ctx.telemetry().addLine("-------------------------------");
        transfer1DetectedTelemetry = ctx.telemetry().addData(
                "Transfer1", "unknown");
        transfer2DetectedTelemetry = ctx.telemetry().addData(
                "Transfer2", "unknown"
        );
        intake1DetectedTelemetry = ctx.telemetry().addData(
                "Intake1", "unknown"
        );
        intake2DetectedTelemetry  = ctx.telemetry().addData(
                "Intake2", "unknown"
        );
        ctx.telemetry().addLine("-------------------------------");
        ballCounterTelemetry = ctx.telemetry().addData(
                "BallCounter/Balls", "waiting");
        poseTelemetry = ctx.telemetry().addData(
                "Pose", "waiting"
        );
        bulkCacheTelemetry= ctx.telemetry().addData(
                "Bulk Cached", "unknown"
        );
        hiveTargetSideTelemetry = ctx.telemetry().addData(
                "Hive Target Side", "unknown"
        );
        ctx.telemetry().addLine("-------------------------------");
        distanceFromGoal = ctx.telemetry().addData(
                "Distance from goal (In): ", "waiting"
        );
        shooterVelocity = ctx.telemetry().addData(
                "Shooter Velocity (t/s): ", "waiting"
        );
        shooterTargetVelocity = ctx.telemetry().addData(
                "Shooter Target Vel (t/s): ", "waiting"
        );

        ctx.telemetry().addLine("-------------------------------");
        withinShootingToleranceTelemetry = ctx.telemetry().addData(
                "Shooting/tolerance: ", "unknown"
        );
        withinTurretToleranceTelemetry = ctx.telemetry().addData(
                "Turret/tolerance: ", "unknown"
        );
        validShootPositionTelemetry = ctx.telemetry().addData(
                "Valid shoot Pos: ", "unknown"
        );


        ctx.telemetry().addLine("-------------------------------");
        pollDurationTelemetry = ctx.telemetry().addData(
                "Loop Times (sec)", ctx.scheduler().getPollDurationSeconds()
        );
        averageFiberTimeTelemetry = ctx.telemetry().addData(
                "Avg Fiber time (sec)", ctx.scheduler().getAverageFiberDurationSeconds()
        );

        ctx.telemetry().addLine("-------------------------------");

        //bulk cache telemetry update
        bulkCacheDaemon.addHandler(event -> {
            bulkCacheTelemetry.setValue(event);
            return EventManager.EventHandled.ok();
        });

        //send localizer pose to drivetrain
        localizer.addHandler(event -> {
            drivetrain.sendMotionState(event);
            poseTelemetry.setValue(event.pose());
            shooterSystem.sendMotionState(event);
            return EventManager.EventHandled.ok();
        });

        //send turret encoder data to turret
        turretEncoder.addHandler(event -> {
            if(event.getAngleType() == AngleHelper.AngleType.Absolute){
                turret.updateAbsoluteAngle(event.getAngle());
            }
            else if(event.getAngleType() == AngleHelper.AngleType.Incremental){
                turret.updateIncrementalAngle(event.getAngle());
            }
            return EventManager.EventHandled.ok();
        });

        //send voltage to shooter & transfer
//        voltageMonitor.addHandler(EventManager.forwardTo(
//                shooter,
//                shooter::updateVoltage
//        ));
//        voltageMonitor.addHandler(EventManager.forwardTo(
//                transfer,
//                transfer::updateVoltage
//        ));

        EventManager.Handler<SensorEvent> ledHandler = evt -> {
            ballCounter.updateCount();
            int numBalls = ballCounter.totalBalls();
            switch(numBalls){
                case 4:
                    leds.setSolidColor(GobildaLightOutputs.ColorMode.Green);
                    ctx.gamepad1().rumble(300);
                    ctx.gamepad2().rumble(300);
                    break;
                case 3:
                    leds.setSolidColor(GobildaLightOutputs.ColorMode.Orange);
                    break;
                case 2:
                    leds.setSolidColor(GobildaLightOutputs.ColorMode.Blue);
                    break;
                case 1:
                    leds.setSolidColor(GobildaLightOutputs.ColorMode.Red);
                    break;
                default:
                    leds.setSolidColor(GobildaLightOutputs.ColorMode.Black);
                    break;
            }
            return EventManager.EventHandled.ok();
        };

        //send transfer sensors -> transfer & intake
        transferSensors.addHandler(event -> {
            if(event.sensorNum == 1){
                transfer.updateBreaker1(event.interrupted);
                intake.updateTransfer1(event.interrupted);
                transfer1DetectedTelemetry.setValue(event.interrupted);
            } else{
                transfer.updateBreaker2(event.interrupted);
                intake.updateTransfer2(event.interrupted);
                transfer2DetectedTelemetry.setValue(event.interrupted);
            }
            ballCounter.updateCount();
            ballCounterTelemetry.setValue(ballCounter.totalBalls());
            return EventManager.EventHandled.ok();
        });
        transferSensors.addHandler(ledHandler);

        //send intake sensors -> intake
        intakeSensors.addHandler(event -> {
            if(event.sensorNum == 1){
                intake.updateIntake1(event.interrupted);
                intake1DetectedTelemetry.setValue(event.interrupted);
            } else{
                intake.updateIntake2(event.interrupted);
                intake2DetectedTelemetry.setValue(event.interrupted);
            }
            ballCounter.updateCount();
            ballCounterTelemetry.setValue(ballCounter.totalBalls());
            return EventManager.EventHandled.ok();
        });
        intakeSensors.addHandler(ledHandler);

        //every time side changes, update shooter
        hiveSideHelper.addHandler(event -> {
            hiveTargetSideTelemetry.setValue(event);
            if(ctx.inLoop()) {
                shooterSystem.lutStatic(event);
            }
            return EventManager.EventHandled.ok();
        });


    }




}
