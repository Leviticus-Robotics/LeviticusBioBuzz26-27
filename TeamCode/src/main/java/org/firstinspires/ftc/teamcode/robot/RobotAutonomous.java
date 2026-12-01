package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.Constants;
import org.firstinspires.ftc.teamcode.game.Alliance;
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
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.TransferGate;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import dev.frozenmilk.dairy.mercurial.continuations.Continuation;
import dev.frozenmilk.dairy.mercurial.ftc.Context;
import dev.frozenmilk.dairy.mercurial.processes.EventManager;

public class RobotAutonomous {

    public final Drivetrain drivetrain;
    public final VoltageMonitor voltageMonitor;
    public final MercurialLocalizer localizer;
    public final Turret turret;
    public final TurretEncoder turretEncoder;
    public final Shooter shooter;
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
    public final Alliance alliance;

    public final Telemetry.Item readyToStart;
    public RobotAutonomous(Context ctx, HiveTargetSide startSide, Alliance alliance){
        drivetrain = new Drivetrain(ctx);
        voltageMonitor = new VoltageMonitor(ctx);
        localizer = Constants.createLocalizer(ctx.hardwareMap());
        turret = new Turret(ctx, false);
        turretEncoder = new TurretEncoder(ctx);
        shooter = new Shooter(ctx);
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
        this.alliance = alliance;

        readyToStart = ctx.telemetry().addData(
                "Setup", "not yet"
        );

        ctx.telemetry().addLine("-------------------------------");
        Telemetry.Item transfer1DetectedTelemetry = ctx.telemetry().addData(
                "Transfer1", "unknown");
        Telemetry.Item transfer2DetectedTelemetry = ctx.telemetry().addData(
                "Transfer2", "unknown"
        );
        Telemetry.Item intake1DetectedTelemetry = ctx.telemetry().addData(
                "Intake1", "unknown"
        );
        Telemetry.Item intake2DetectedTelemetry  = ctx.telemetry().addData(
                "Intake2", "unknown"
        );
        ctx.telemetry().addLine("-------------------------------");
        Telemetry.Item ballCounterTelemetry = ctx.telemetry().addData(
                "BallCounter/Balls", "waiting");
        Telemetry.Item poseTelemetry = ctx.telemetry().addData(
                "Pose", "waiting"
        );
        Telemetry.Item bulkCacheTelemetry= ctx.telemetry().addData(
                "Bulk Cached", "unknown"
        );
        Telemetry.Item allianceTelemetry = ctx.telemetry().addData(
                "Alliance", alliance
        );
        Telemetry.Item hiveTargetSideTelemetry = ctx.telemetry().addData(
                "Hive Target Side", "unknown"
        );
        ctx.telemetry().addLine("-------------------------------");
        Telemetry.Item distanceFromGoal = ctx.telemetry().addData(
                "Distance from goal (In): ", "waiting"
        );
        Telemetry.Item shooterVelocity = ctx.telemetry().addData(
                "Shooter Velocity (t/s): ", "waiting"
        );
        Telemetry.Item shooterTargetVelocity = ctx.telemetry().addData(
                "Shooter Target Vel (t/s): ", "waiting"
        );

        ctx.telemetry().addLine("-------------------------------");
        Telemetry.Item withinShootingToleranceTelemetry = ctx.telemetry().addData(
                "Shooting/tolerance: ", "unknown"
        );
        Telemetry.Item withinTurretToleranceTelemetry = ctx.telemetry().addData(
                "Turret/tolerance: ", "unknown"
        );
        Telemetry.Item validShootPositionTelemetry = ctx.telemetry().addData(
                "Valid shoot Pos: ", "unknown"
        );


        ctx.telemetry().addLine("-------------------------------");
        Telemetry.Item pollDurationTelemetry = ctx.telemetry().addData(
                "Loop Times (sec)", ctx.scheduler().getPollDurationSeconds()
        );
        Telemetry.Item averageFiberTimeTelemetry = ctx.telemetry().addData(
                "Avg Fiber time (sec)", ctx.scheduler().getAverageFiberDurationSeconds()
        );

        ctx.telemetry().addLine("-------------------------------");


        //send shooter calculated turret angle to turret
        shooter.setHeadingChannel(turret.getTargetHeadingsChannel());

        //bulk cache telemetry update
        bulkCacheDaemon.addHandler(event -> {
            bulkCacheTelemetry.setValue(event);
            return EventManager.EventHandled.ok();
        });

        //send localizer pose to drivetrain
        localizer.addHandler(event -> {
            drivetrain.sendMotionState(event);
            poseTelemetry.setValue(event.pose());
            shooter.sendMotionState(event);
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
        voltageMonitor.addHandler(EventManager.forwardTo(
                shooter,
                shooter::updateVoltage
        ));
        voltageMonitor.addHandler(EventManager.forwardTo(
                transfer,
                transfer::updateVoltage
        ));

        EventManager.Handler<SensorEvent> ledHandler = evt -> {
            ballCounter.updateCount();
            int numBalls = ballCounter.totalBalls();
            switch(numBalls){
                case 4:
                    leds.setSolidColor(GobildaLightOutputs.ColorMode.Green);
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
                shooter.lutStatic(alliance, hiveSideHelper.getSide());
            }
            return EventManager.EventHandled.ok();
        });


    }




}
