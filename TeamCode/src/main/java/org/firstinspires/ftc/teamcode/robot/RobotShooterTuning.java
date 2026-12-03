package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.util.Option.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.Constants;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.helper.AngleHelper;
import org.firstinspires.ftc.teamcode.localization.mercurial.MercurialLocalizer;
import org.firstinspires.ftc.teamcode.sensor.HiveSideHelper;
import org.firstinspires.ftc.teamcode.sensor.TurretEncoder;
import org.firstinspires.ftc.teamcode.sensor.VoltageMonitor;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSystem;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.TransferGate;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.List;

import dev.frozenmilk.dairy.mercurial.ftc.Context;
import dev.frozenmilk.dairy.mercurial.processes.EventManager;

//this robot class is for tuning the shooter in TeleOp
//shooter P, kS, kV constants, shooter LUT, SOTM
//uses simple intake transfer shoot(no ball detectors being used)

@Config
@Disabled
@Deprecated
public class RobotShooterTuning {
    Shooter shooter;
    ShooterSystem shooterSystem;
    Turret turret;
    Intake intake;
    Transfer transfer;
    TransferGate transferGate;
    Telemetry.Item poseTelemetry;
    Telemetry.Item velocityTelemetry;
    Telemetry.Item turretPositionTelemetry;
    Telemetry.Item turretAngleTelemetry;

    HiveSideHelper sideMachine;
    MercurialLocalizer localizer;
    Drivetrain drivetrain;
    TurretEncoder turretEncoder;
    VoltageMonitor voltageMonitor;
    public static double targetVelocity = 1520;//ticks per second
    public static double TURRET_TEST_ANGLE = 0;//degrees
    public static double TURRET_TEST_POSITION = 0.5;
    public static boolean useBulkReading = false;
    public static double targetHoodPos = 0.6;
    List<LynxModule> allHubs;
    public boolean TURRET_SYNCED = false;
    public RobotShooterTuning(Context ctx, HiveTargetSide startSide){

        if(useBulkReading){
            allHubs = ctx.hardwareMap().getAll(LynxModule.class);

            for (LynxModule hub : allHubs) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            }
        }
        sideMachine = new HiveSideHelper(startSide);
        poseTelemetry = ctx.telemetry().addData("Localizer Pose: ", "unknown");
        velocityTelemetry = ctx.telemetry().addData("Shooter Velocity (ticks/sec): ", 0);

        turretPositionTelemetry = ctx.telemetry().addData("Turret Position: ", 0);
        turretAngleTelemetry = ctx.telemetry().addData("Turret Enocder Angle", 0);
        localizer = Constants.createLocalizer(ctx.hardwareMap());

        turretEncoder = new TurretEncoder(ctx);
        voltageMonitor = new VoltageMonitor(ctx);

        intake = new Intake(ctx);
        transfer = new Transfer(ctx);

        shooter = new Shooter(ctx);
        turret = new Turret(ctx, true);
        shooterSystem = new ShooterSystem(shooter, turret);
        transferGate = new TransferGate(ctx);
        drivetrain = new Drivetrain(ctx);


        localizer.addHandler(event -> {
            poseTelemetry.setValue(event.pose());
            drivetrain.sendMotionState(event);
            shooterSystem.sendMotionState(event);
            return EventManager.EventHandled.ok();
        });


        //pass in the voltage to intake state machine
        voltageMonitor.addHandler(EventManager.forwardTo(
                intake,
                intake::updateVoltage
        ));

        //pass in the voltage to transfer state machine
        voltageMonitor.addHandler(EventManager.forwardTo(
                transfer,
                transfer::updateVoltage
        ));


        //send localizer pose to shooter state machine
        voltageMonitor.addHandler(EventManager.forwardTo(
                shooter,
                shooter::updateVoltage
        ));

        turretEncoder.addHandler(event -> {
            if (event.getAngleType() == AngleHelper.AngleType.Absolute) {
                turret.updateAbsoluteAngle(event.getAngle());
            } else if (event.getAngleType() == AngleHelper.AngleType.Incremental) {
                turret.updateIncrementalAngle(event.getAngle());
            }
            return EventManager.EventHandled.ok();
        });

        transferGate = new TransferGate(ctx);
        //resetting encoder has to be in teleop main class
    }

    public void updateTelemetry() {
        if (useBulkReading) {
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }
        }
        Telemetry dashboardTelem = FtcDashboard.getInstance().getTelemetry();
        dashboardTelem.addData("Velocity", shooter.getVelocity());
        dashboardTelem.update();
        velocityTelemetry.setValue(shooter.getVelocity());
//        poseTelemetry.setValue(localizer.pose());
//        turretPositionTelemetry.setValue(turret.servoGroup.getRawPosition());
//        turretAngleTelemetry.setValue(turret.currentTurretAngle());
    }


    public void shoot(){
        transferGate.setOpen();
        intake.fixedPower(1.0);
        transfer.fixedPower(1.0);
    }
    public void resetGate(){
        transferGate.setClosed();
    }

    public void intake(){
        intake.fixedPower(1.0);
        transfer.runPowerTillDetection(1.0);
    }
    public static double power = 0;
    //use Desmos to graph the chart between x: power & y: velocity * (current voltage/ target voltage)
    //y-intercept is the kS term, m is the kV term
    public void tuneKsKv(){
        turret.hold();
        shooter.fixedPower(power, some(targetHoodPos));
    }

    //run target velocity, tune P and maybe D
    public void tunePID(){
        turret.hold();
        shooter.fixedVelocity(some(targetVelocity), some(targetHoodPos));
    }

    //plug in different target velocities and obeserve the distance from goal
    //pick velocities that work at each point, and add to the LUT
    public void tuneDistVelLUT(){
        turret.hold();
        shooter.fixedVelocity(some(targetVelocity), some(hoodTestPosition));
    }

    public void tuneDistHoodLUT(){
        turret.hold();
        shooter.fixedVelocity(some(targetVelocity), none());
    }
    public void testDistLUT(){
        shooterSystem.lutStatic(sideMachine.getSide());
        shooter.followShotTargets();
    }

    public static double hoodTestPosition = 0.5;

    //set hood to different position to get for hood LUT
    //observe whether balls go in and the distance from goal
    public void tuneHood() {
        turret.hold();
        shooter.fixedVelocity(some(0.0), some(hoodTestPosition));
    }

    //after setting to the start position
    //do this once in selected programs
    public void resetTurretEncoder(){
        if(!TURRET_SYNCED){
            turretEncoder.zeroIncremental();
            turretEncoder.resetFromAbsolute();
            TURRET_SYNCED = true;
        }
    }


//    public void testRawTurretAngle(){
//        Angle target = Angle.fromDegrees(TURRET_TEST_ANGLE);
//        turret.setRawAngle(target);
//    }
//    public void testOptimizedTurretAngle(){
//        Angle target = Angle.fromDegrees(TURRET_TEST_ANGLE);
//        turret.setOptimizedAngle(target);
//    }
//    //set turret from 0 to 1 and find total encoder range
//    public void setTurretSetPosition(){
//        turret.setRawPosition(TURRET_TEST_POSITION);
//    }
}

