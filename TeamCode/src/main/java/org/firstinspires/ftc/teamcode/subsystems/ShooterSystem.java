package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.constants.Constants.GAME_FIELD_LENGTH_INCH;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.seattlesolvers.solverslib.util.InterpLUT;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.util.Angle;
import org.firstinspires.ftc.teamcode.util.MathFunctions;

import java.util.Objects;
import java.util.concurrent.TimeUnit;

import dev.frozenmilk.dairy.mercurial.processes.Channel;
import dev.frozenmilk.dairy.mercurial.processes.SwitchedStateMachine;

/** Coordinates aiming across the shooter and turret supplied by the robot. */
@Config
public class ShooterSystem extends SwitchedStateMachine {
    // Points and zone boundaries are in the localizer's alliance-relative frame.
    public static Pose AIM_LEFT_1 = new Pose(57.5, GAME_FIELD_LENGTH_INCH - 53);
    public static Pose AIM_LEFT_2 = new Pose(57.5, GAME_FIELD_LENGTH_INCH - 53);
    public static Pose AIM_RIGHT_1 = new Pose(57.5, 53);
    public static Pose AIM_RIGHT_2 = new Pose(57.5, 53);
    public static double[] WITHIN_SHOOTING_RANGE = {1, 10, -1, 154};
    public static long MOTION_TIMEOUT_MS = 250;

    private final Shooter shooter;
    private final Turret turret;
    private final AimCalculator aimCalculator = new AimCalculator();
    private final Channel<MotionSample> motionStates = linkedSingleChannel();
    private AimSolution latestAim;

    public ShooterSystem(Shooter shooter, Turret turret) {
        this.shooter = Objects.requireNonNull(shooter, "shooter");
        this.turret = Objects.requireNonNull(turret, "turret");
    }

    @NonNull
    @Override
    protected Mode init() {
        // Start off and let each subsystem run its own startup behavior.
        return mode(self -> self);
    }

    public void lutStatic(HiveTargetSide side) {
        switchTo(aimMode(side, aimCalculator::staticAim));
    }

    public void lutSotm(HiveTargetSide side) {
        switchTo(aimMode(side, aimCalculator::sotmAim));
    }

    public void off() {
        switchTo(entranceMode(previous -> {
            clearTargets();
            shooter.idle();
            turret.hold();
        }));
    }

    public void sendMotionState(MotionState motion) {
        motionStates.send(new MotionSample(Objects.requireNonNull(motion, "motion"), System.nanoTime()));
    }

    private Mode aimMode(HiveTargetSide side, AimSolver solver) {
        Objects.requireNonNull(side, "side");
        return entranceMode(previous -> {
            clearTargets();
            turret.trackTargets();
            publishTargets(side, solver);
        }, self -> {
            publishTargets(side, solver);
            return self;
        });
    }

    private void publishTargets(HiveTargetSide side, AimSolver solver) {
        MotionSample sample = freshMotion();
        AimSolution aim = sample == null ? null : solver.calculate(sample.motion, getPose1(side), getPose2(side));
        if (aim == null || !aim.isValid()) {
            clearTargets();
            return;
        }

        latestAim = aim;
        shooter.targetsChannel().send(new Shooter.Targets(aim.velocity, aim.hood));
        turret.headingsChannel().send(aim.turretHeading);
    }

    private void clearTargets() {
        latestAim = null;
        shooter.targetsChannel().poll();
        turret.headingsChannel().poll();
    }

    private MotionSample freshMotion() {
        MotionSample sample = motionStates.query();
        return sample != null && System.nanoTime() - sample.receivedAt
                <= TimeUnit.MILLISECONDS.toNanos(MOTION_TIMEOUT_MS) ? sample : null;
    }

    /** Checks flywheel speed and turret angle. The caller can also require a valid shooting position. */
    public boolean isReadyToShoot(double velocityTolerance, double angleToleranceRadians) {
        AimSolution aim = latestAim;
        return isAtShootingTargetVelocity(aim, velocityTolerance)
                && turret.isTrackingAtAngle(aim.turretHeading, angleToleranceRadians);
    }

    public boolean isAtShootingTargetVelocity(double tolerance) {
        return isAtShootingTargetVelocity(latestAim, tolerance);
    }

    private boolean isAtShootingTargetVelocity(AimSolution aim, double tolerance) {
        return aim != null && aim.velocity > 0 && freshMotion() != null
                && shooter.isFollowingAtVelocity(aim.velocity, tolerance);
    }

    static Pose getPose1(HiveTargetSide side) {
        return side == HiveTargetSide.Right ? AIM_RIGHT_1 : AIM_LEFT_1;
    }

    static Pose getPose2(HiveTargetSide side) {
        return side == HiveTargetSide.Right ? AIM_RIGHT_2 : AIM_LEFT_2;
    }

    public double getShootingTargetVelocity() {
        return latestAim == null ? Double.NaN : latestAim.velocity;
    }

    public double getDistanceFromGoal() {
        return latestAim == null ? Double.NaN : latestAim.distance;
    }

    public boolean isValidShootPosition(HiveTargetSide side) {
        MotionSample sample = freshMotion();
        if (sample == null || side == null) return false;
        Pose pose = sample.motion.pose();
        double[] bounds = WITHIN_SHOOTING_RANGE;
        double first = bounds[0] * pose.x() + bounds[1];
        double second = bounds[2] * pose.x() + bounds[3];
        return side == HiveTargetSide.Right
                ? pose.y() <= Math.min(first, second)
                : pose.y() >= Math.max(first, second);
    }

    private static final class MotionSample {
        final MotionState motion;
        final long receivedAt;

        MotionSample(MotionState motion, long receivedAt) {
            this.motion = motion;
            this.receivedAt = receivedAt;
        }
    }


    @FunctionalInterface
    private interface AimSolver {
        AimSolution calculate(MotionState motion, Pose first, Pose second);
    }

    private static final class AimSolution {
        final double velocity;
        final double hood;
        final Angle turretHeading;
        final double distance;

        AimSolution(double velocity, double hood, double turretHeading, double distance) {
            this.velocity = velocity;
            this.hood = hood;
            this.turretHeading = Angle.fromRadians(turretHeading);
            this.distance = distance;
        }

        boolean isValid() {
            return Double.isFinite(velocity) && velocity >= 0 && Double.isFinite(hood)
                    && Double.isFinite(turretHeading.toRadians()) && Double.isFinite(distance);
        }
    }

    @Config("ShooterSystem Aim Calculator")
    public static class AimCalculator {
        public static double[] distances = {20, 30, 40, 50, 60, 70, 80};
        public static double[] velocities = {1350, 1370, 1390, 1420, 1460, 1510, 1560};
        public static double[] velCorrectionFactor = {0.4, 0.5, 0.6, 0.54, 0.85, 0.9, 0.96};
        public static double[] hoodPositions = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
        public static int iterations = 10;
        public static double robotHeadingAimCorrectionFactor = 0;

        private final InterpLUT velocity = new InterpLUT();
        private final InterpLUT motionCorrection = new InterpLUT();
        private final InterpLUT hood = new InterpLUT();
        private final double minDistance;
        private final double maxDistance;

        AimCalculator() {
            int size = distances.length;
            if (size < 2 || velocities.length != size || velCorrectionFactor.length != size
                    || hoodPositions.length != size) {
                throw new IllegalArgumentException("Shooter LUT arrays need matching lengths and at least two points");
            }
            for (int i = 0; i < size; i++) {
                if (!Double.isFinite(distances[i]) || !Double.isFinite(velocities[i])
                        || !Double.isFinite(velCorrectionFactor[i]) || !Double.isFinite(hoodPositions[i])) {
                    throw new IllegalArgumentException("Shooter LUT entries must be finite");
                }
                velocity.add(distances[i], velocities[i]);
                motionCorrection.add(distances[i], velCorrectionFactor[i]);
                hood.add(distances[i], hoodPositions[i]);
            }
            velocity.createLUT();
            motionCorrection.createLUT();
            hood.createLUT();
            minDistance = distances[0];
            maxDistance = distances[size - 1];
        }

        private AimSolution staticAim(MotionState motion, Pose first, Pose second) {
            Pose pose = motion.pose();
            double firstBearing = bearing(pose, first);
            double secondBearing = bearing(pose, second);
            double midpointBearing = firstBearing
                    + MathFunctions.normalizeAngle(secondBearing - firstBearing) / 2;
            double distance = (pose.distance(first) + pose.distance(second)) / 2;
            return buildAimSolution(pose, distance, distance, midpointBearing, 0);
        }

        private AimSolution sotmAim(MotionState motion, Pose first, Pose second) {
            Pose pose = motion.pose();
            double dx = (first.x() + second.x()) / 2 - pose.x();
            double dy = (first.y() + second.y()) / 2 - pose.y();
            double distance = Math.hypot(dx, dy);
            if (distance == 0) return staticAim(motion, first, second);

            Velocity robotVelocity = motion.velocity();
            double along = (robotVelocity.vx * dx + robotVelocity.vy * dy) / distance;
            double rightward = (robotVelocity.vx * dy - robotVelocity.vy * dx) / distance;
            double lookupDistance = distance;
            for (int i = 0; i < iterations; i++) {
                lookupDistance = MathUtils.clamp(lookupDistance, minDistance, maxDistance);
                double k = motionCorrection.get(lookupDistance);
                double predicted = lookupDistance + k * along;
                double lateral = k * rightward;
                double forward = forwardDistance(predicted, lateral);
                double ideal = forward > 0 ? (distance / forward) * predicted : distance;
                lookupDistance += ideal - predicted;
            }

            lookupDistance = MathUtils.clamp(lookupDistance, minDistance, maxDistance);
            double k = motionCorrection.get(lookupDistance);
            double lateral = k * rightward;
            double forward = forwardDistance(lookupDistance + k * along, lateral);
            // Rightward robot motion needs a counterclockwise correction.
            return buildAimSolution(pose, distance, lookupDistance,
                    Math.atan2(dy, dx), Math.atan2(lateral, forward));
        }

        private static double forwardDistance(double predicted, double lateral) {
            return Math.sqrt(Math.max(0, predicted * predicted - lateral * lateral));
        }

        private static double bearing(Pose from, Pose to) {
            return Math.atan2(to.y() - from.y(), to.x() - from.x());
        }

        private AimSolution buildAimSolution(Pose pose, double distance, double lookupDistance,
                                             double fieldBearing, double headingCorrection) {
            double relative = MathFunctions.normalizeAngle((fieldBearing - pose.heading()) % (2 * Math.PI));
            double heading = relative * (1 + robotHeadingAimCorrectionFactor) + headingCorrection;
            return new AimSolution(velocity.get(lookupDistance), hood.get(lookupDistance),
                    MathFunctions.normalizeAngle(heading % (2 * Math.PI)),
                    distance);
        }
    }
}
