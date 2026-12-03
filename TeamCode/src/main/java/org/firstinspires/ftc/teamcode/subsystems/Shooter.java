package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.util.Option.*;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ConfigNames;
import org.firstinspires.ftc.teamcode.hardware.MotorEx;
import org.firstinspires.ftc.teamcode.util.Option;

import java.util.Objects;

import dev.frozenmilk.dairy.mercurial.ftc.Context;
import dev.frozenmilk.dairy.mercurial.processes.Channel;
import dev.frozenmilk.dairy.mercurial.processes.SwitchedStateMachine;

/** Owns the flywheel motors and hood servo. Velocity targets are in ticks/sec. */
@Config
public class Shooter extends SwitchedStateMachine {
    public static double[] pidCoefficients = {0.004, 0, 0};
    public static double[] feedforwardCoefficients = {0.0325, 0.00037090, 0};
    public static boolean usePIDCoefficients = true;
    public static boolean useFeedforwardCoefficients = true;
    public static boolean HOOD_SERVO_INVERTED = false;
    public static double DEFAULT_VELOCITY = 800;
    public static double DEFAULT_HOOD = 0.5;
    public static double DEFAULT_TOLERANCE = 50;
    public double initPulledVoltage = 0;

    private static final long MOTOR_UPDATE_INTERVAL_NANOS = 15_000_000L;
    double SHOOTER_OFFSET_VELOCITY = 0;

    private final MotorEx shooterLeft;
    private final MotorEx shooterRight;
    private final ServoEx hoodServo;
    private final Telemetry.Item stateTelemetry;
    private final Channel<Targets> targets = linkedSingleChannel();
    private final Mode idleMode;
    private final Mode trackTargetsMode;
    private long nextMotorUpdateNanos = System.nanoTime();
    private double currentVoltage;
    private double currentTargetVelocity;
    boolean useInitVoltage = true;
    //use init voltage and not current voltage in controller

    public Shooter(Context ctx) {
        stateTelemetry = ctx.telemetry().addData("Shooter state", "initializing");
        shooterLeft = new MotorEx(ctx.hardwareMap(), ConfigNames.shooterLeft);
        shooterRight = new MotorEx(ctx.hardwareMap(), ConfigNames.shooterRight);
        shooterLeft.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterLeft.setInverted(true);
        shooterRight.setInverted(false);
        hoodServo = new ServoEx(ctx.hardwareMap(), ConfigNames.hoodServo);
        hoodServo.setInverted(HOOD_SERVO_INVERTED);

        if (usePIDCoefficients) {
            shooterLeft.setVeloCoefficients(pidCoefficients[0], pidCoefficients[1], pidCoefficients[2]);
        }
        if (useFeedforwardCoefficients) {
            shooterLeft.setFeedforwardCoefficients(
                    feedforwardCoefficients[0], feedforwardCoefficients[1], feedforwardCoefficients[2]);
        }

        idleMode = fixedVelocityMode("Idle", some(0.0), none());
        trackTargetsMode = entranceMode(previous -> {
            if (previous != trackTargetsMode()) {
                configureVelocityControl();
                stateTelemetry.setValue("Following shot targets");
            }
            applyTrackingTargets();
        }, self -> {
            applyTrackingTargets();
            return self;
        });
    }

    @NonNull
    @Override
    protected Mode init() {
        return idleMode;
    }

    public void idle() {
        switchTo(idleMode);
    }

    /** Each empty option selects its corresponding default. */
    public void fixedVelocity(Option<Double> velocity, Option<Double> hood) {
        Objects.requireNonNull(velocity, "velocity");
        Objects.requireNonNull(hood, "hood");
        switchTo(fixedVelocityMode("Fixed velocity", velocity, hood));
    }

    public void fixedPower(double power, Option<Double> hood) {
        Objects.requireNonNull(hood, "hood");
        if (!Double.isFinite(power) || !Double.isFinite(hood.unwrapOr(DEFAULT_HOOD))) {
            throw new IllegalArgumentException("Power and hood position must be finite");
        }
        double clampedPower = MathUtils.clamp(power, 0, 1);
        switchTo(entranceMode(previous -> {
            stateTelemetry.setValue("Fixed power");
            currentTargetVelocity = clampedPower == 0 ? 0 : Double.NaN;
            shooterLeft.setRunMode(Motor.RunMode.RawPower);
            shooterLeft.setPowerUncached(clampedPower);
            shooterRight.setPowerUncached(clampedPower);
            applyHood(hood.unwrapOr(DEFAULT_HOOD));
        }));
    }

    public void trackTargets() {
        switchTo(trackTargetsMode);
    }

    Channel<Targets> targetsChannel() {
        return targets;
    }

    private Mode trackTargetsMode() {
        return trackTargetsMode;
    }

    private Mode fixedVelocityMode(String name, Option<Double> velocity, Option<Double> hood) {
        return entranceMode(previous -> {
            configureVelocityControl();
            stateTelemetry.setValue(name);
            applyTargets(velocity.unwrapOr(DEFAULT_VELOCITY), hood.unwrapOr(DEFAULT_HOOD));
        }, self -> {
            applyTargets(velocity.unwrapOr(DEFAULT_VELOCITY), hood.unwrapOr(DEFAULT_HOOD));
            return self;
        });
    }

    private void applyTrackingTargets() {
        Targets target = targets.query();
        if (target == null) {
            applyTargets(0, DEFAULT_HOOD);
        } else {
            applyTargets(target.velocity, target.hood);
        }
    }

    private void configureVelocityControl() {
        shooterLeft.setRunMode(Motor.RunMode.VelocityControl);
        shooterRight.setRunMode(Motor.RunMode.RawPower);
    }

    private void applyTargets(double velocity, double hood) {
        boolean stopping = velocity == 0 && currentTargetVelocity != 0;
        currentTargetVelocity = velocity;
        long now = System.nanoTime();
        if (stopping || now - nextMotorUpdateNanos >= 0) {
            if (currentTargetVelocity == 0) {
                shooterLeft.setPowerUncached(0);
                shooterRight.setPowerUncached(0);
            } else {
                double voltage;
                if(useInitVoltage) {
                    voltage = Double.isFinite(initPulledVoltage) && initPulledVoltage > 0
                            ? initPulledVoltage : MotorEx.REFERENCE_VOLTAGE;
                } else{
                    voltage = Double.isFinite(currentVoltage) && currentVoltage > 0
                            ? currentVoltage : MotorEx.REFERENCE_VOLTAGE;
                }
                // Only the left motor has an encoder. Update both motors together.
                shooterLeft.set(currentTargetVelocity + SHOOTER_OFFSET_VELOCITY, voltage);
                shooterRight.setPowerUncached(shooterLeft.getLastPower());
            }
            nextMotorUpdateNanos = now + MOTOR_UPDATE_INTERVAL_NANOS;
        }
        applyHood(hood);
    }

    private void applyHood(double position) {
        if (Double.isFinite(position)) {
            hoodServo.set(MathUtils.clamp(position, 0, 1));
        }
    }

    public void updateVoltage(double voltage) {
        currentVoltage = voltage;
    }

    public double getVelocity() {
        return shooterLeft.getCorrectedVelocity();
    }

    public double getCurrentTargetVelocity() {
        return currentTargetVelocity;
    }

    public boolean isAtCurrentTargetVelocity(double tolerance) {
        return atVelocity(currentTargetVelocity, tolerance);
    }

    boolean isFollowingAtVelocity(double velocity, double tolerance) {
        return currentTargetVelocity > 0 && mode() == trackTargetsMode
                && Math.abs(currentTargetVelocity - velocity) <= tolerance
                && atVelocity(velocity, tolerance);
    }

    private boolean atVelocity(double velocity, double tolerance) {
        return Double.isFinite(velocity) && Double.isFinite(tolerance) && tolerance >= 0
                && Math.abs(getVelocity() - velocity) <= tolerance;
    }

    static final class Targets {
        final double velocity;
        final double hood;

        Targets(double velocity, double hood) {
            this.velocity = velocity;
            this.hood = hood;
        }
    }

    public void setInitPulledVoltage(double voltage){
        initPulledVoltage = voltage;
    }

    public void setShooterOffset(double offset){
        SHOOTER_OFFSET_VELOCITY = offset;
    }
    public void incremntShooterOffset(double offset){
        SHOOTER_OFFSET_VELOCITY += offset;
    }
}
