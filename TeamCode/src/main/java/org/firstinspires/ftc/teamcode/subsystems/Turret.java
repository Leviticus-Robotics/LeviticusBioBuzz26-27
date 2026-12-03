package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ConfigNames;
import org.firstinspires.ftc.teamcode.hardware.CachedServoEx;
import org.firstinspires.ftc.teamcode.util.Angle;
import org.firstinspires.ftc.teamcode.util.Range;

import dev.frozenmilk.dairy.mercurial.ftc.Context;
import dev.frozenmilk.dairy.mercurial.processes.Channel;
import dev.frozenmilk.dairy.mercurial.processes.SwitchedStateMachine;

/** Owns the turret servos. Public angle targets are intake-relative. */
@Config
public class Turret extends SwitchedStateMachine {
    public static Range servoRange = new Range(0, 1);
    public static Range availableRange = new Range(0, 1);
    public static double SERVO_CENTER_POSITION = 0.5;
    public static Angle ANALOG_ENCODER_CENTER_POS = Angle.fromDegrees(-2);
    public static Angle TURRET_CENTER_ANGLE = Angle.fromRadians(-Math.PI);
    public static Angle TURRET_HALF_TRAVEL = Angle.fromDegrees(173);
    public static double TURRET_OFFSET_SERVO_DELTA = 0;
    public static double offsetServos = 0.01;
    public static double AIM_TRIM_STEP_DEG = 2;
    public static boolean SERVO_LEFT_INVERTED = true;
    public static boolean SERVO_RIGHT_INVERTED = false;

    private final CachedServoEx servoLeft;
    private final CachedServoEx servoRight;
    private final Telemetry.Item stateTelemetry;
    private final Channel<Angle> headings = linkedSingleChannel();
    private final Mode startMode;
    private final Mode holdMode;
    private final Mode trackTargetsMode;

    private Angle incrementalAngle;
    private Angle absoluteAngle;
    private Angle targetTurretAngle;
    private double aimTrimRadians;

    public Turret(Context ctx, boolean resetCenter) {
        servoLeft = new CachedServoEx(ctx.hardwareMap(), ConfigNames.turretServo1)
                .setInverted(SERVO_LEFT_INVERTED);
        servoRight = new CachedServoEx(ctx.hardwareMap(), ConfigNames.turretServo2)
                .setInverted(SERVO_RIGHT_INVERTED);
        stateTelemetry = ctx.telemetry().addData("Turret state", "initializing");
        holdMode = entranceMode(previous -> {
            targetTurretAngle = null;
            stateTelemetry.setValue("Holding position");
        });
        startMode = resetCenter
                ? rawPositionMode(SERVO_CENTER_POSITION + TURRET_OFFSET_SERVO_DELTA, false)
                : holdMode;
        trackTargetsMode = entranceMode(previous -> {
            stateTelemetry.setValue("Tracking heading");
            applyHeadingTarget();
        }, self -> {
            applyHeadingTarget();
            return self;
        });
    }

    @NonNull
    @Override
    protected Mode init() {
        return startMode;
    }

    public void trackTargets() {
        switchTo(trackTargetsMode);
    }

    Channel<Angle> headingsChannel() {
        return headings;
    }

    /** Keeps the last servo command and leaves tracking mode. */
    public void hold() {
        switchTo(holdMode);
    }

    public void disableServos() {
        switchTo(entranceMode(previous -> {
            targetTurretAngle = null;
            stateTelemetry.setValue("Servos disabled");
            servoLeft.disable();
            servoRight.disable();
        }));
    }

    public double getRightServoCommand() {
        return servoRight.get();
    }

    public void fixedAngle(Angle intakeAngle) {
        if (intakeAngle == null || !Double.isFinite(intakeAngle.toRadians())) {
            throw new IllegalArgumentException("Turret angle must be finite");
        }
        switchTo(entranceMode(previous -> {
            stateTelemetry.setValue("Fixed angle");
            applyAngle(intakeAngle, 0);
        }, self -> {
            applyAngle(intakeAngle, 0);
            return self;
        }));
    }

    /** Sets a servo position for turret calibration. */
    public void setRawPosition(double position, boolean offsetRightServo) {
        if (!Double.isFinite(position)) {
            throw new IllegalArgumentException("Turret servo position must be finite");
        }
        switchTo(rawPositionMode(position, offsetRightServo));
    }

    private Mode rawPositionMode(double position, boolean offsetRightServo) {
        return entranceMode(previous -> {
            targetTurretAngle = null;
            stateTelemetry.setValue("Raw servo position");
            applyServoPosition(position, offsetRightServo);
        }, self -> {
            applyServoPosition(position, offsetRightServo);
            return self;
        });
    }

    private void applyHeadingTarget() {
        Angle heading = headings.query();
        if (heading == null) {
            targetTurretAngle = null;
        } else {
            applyAngle(heading, aimTrimRadians);
        }
    }

    private void applyAngle(Angle intakeAngle, double trim) {
        targetTurretAngle = toTurretAngle(intakeAngle, trim);
        double halfTravel = TURRET_HALF_TRAVEL.toRadians();
        double fraction = (targetTurretAngle.toRadians() + halfTravel) / (2 * halfTravel);
        double position = servoRange.getValueFromRatio(fraction) + TURRET_OFFSET_SERVO_DELTA;
        applyServoPosition(position, false);
    }

    private void applyServoPosition(double position, boolean offsetRightServo) {
        servoLeft.set(availableRange.clip(position));
        servoRight.set(availableRange.clip(position + (offsetRightServo ? offsetServos : 0)));
    }

    private static Angle toTurretAngle(Angle intakeAngle, double trim) {
        return Angle.fromRadians(intakeAngle.toRadians() - TURRET_CENTER_ANGLE.toRadians() + trim).wrap();
    }

    private static Angle toIntakeAngle(Angle encoderAngle) {
        return Angle.fromRadians(TURRET_CENTER_ANGLE.toRadians()
                + encoderAngle.toRadians() - ANALOG_ENCODER_CENTER_POS.toRadians()).wrap();
    }

    public void updateIncrementalAngle(Angle angle) {
        incrementalAngle = toIntakeAngle(angle);
    }

    public Angle updateAbsoluteAngle(Angle angle) {
        absoluteAngle = toIntakeAngle(angle);
        return absoluteAngle;
    }

    public Angle currentIncrementalPosition() {
        return incrementalAngle;
    }

    public Angle currentAbsolutePosition() {
        return absoluteAngle;
    }

    public void adjustAimTrimDeg(double deltaDegrees) {
        if (Double.isFinite(deltaDegrees)) aimTrimRadians += Math.toRadians(deltaDegrees);
    }

    public void resetAimTrim() {
        aimTrimRadians = 0;
    }

    public boolean isAtAngle(double toleranceRadians) {
        return atAngle(targetTurretAngle, toleranceRadians);
    }

    boolean isTrackingAtAngle(Angle heading, double toleranceRadians) {
        Angle expected = toTurretAngle(heading, aimTrimRadians);
        return targetTurretAngle != null && mode() == trackTargetsMode
                && Math.abs(targetTurretAngle.toRadians() - expected.toRadians()) <= toleranceRadians
                && atAngle(expected, toleranceRadians);
    }

    private boolean atAngle(Angle target, double toleranceRadians) {
        if (target == null || incrementalAngle == null
                || !Double.isFinite(toleranceRadians) || toleranceRadians < 0) return false;
        double measured = toTurretAngle(incrementalAngle, 0).toRadians();
        return Math.abs(target.toRadians() - measured) <= toleranceRadians;
    }
}
