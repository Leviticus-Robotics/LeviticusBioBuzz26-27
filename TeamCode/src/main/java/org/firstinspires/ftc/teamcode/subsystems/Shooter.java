package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.constants.Constants.GAME_FIELD_LENGTH_INCH;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.util.InterpLUT;
import com.seattlesolvers.solverslib.util.MathUtils;


import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.constants.Constants;
import org.firstinspires.ftc.teamcode.hardware.MotorEx;
import org.firstinspires.ftc.teamcode.constants.ConfigNames;
import org.firstinspires.ftc.teamcode.util.Angle;
import org.firstinspires.ftc.teamcode.util.MathFunctions;
import dev.frozenmilk.dairy.mercurial.ftc.Context;
import dev.frozenmilk.dairy.mercurial.ftc.GamepadD;
import dev.frozenmilk.dairy.mercurial.processes.Channel;
import dev.frozenmilk.dairy.mercurial.processes.SwitchedStateMachine;



/** Shooter
 * Modes: SOTM w/ LUT, Static LUT, Raw Power, Raw Velocity, Off
 * Uses: 2 motors (shooter) attached to the same axle
 * Using Motor Group so that only PID one motor, set the other to the same values
 */
@Config
//Single Shooter Motor: LUT Mode, SOTM, Regular Velocity, Regular Power
public class Shooter extends SwitchedStateMachine {
    public MotorEx shooterLeft; // has the encoder
    public MotorEx shooterRight; // motor wire is right
    ServoEx hoodServo;
    Channel<MotionState> motionStates = linkedSingleChannel();
    public static double[] pidCoefficients = new double[] {0.004, 0.0, 0.0};
    public static double[] feedforwardCoefficients = new double[]{0.0325, 0.00037090, 0};
    public static boolean usePIDCoefficients = true;
    public static boolean useFeedforwardCoefficients = true;
    public static boolean HOOD_SERVO_INVERTED = false;
    public static double HOOD_DEFAULT = 0.5;
    public double distanceFromGoal;

//    public static boolean DIRECTION_REVERSE = false;
    public static Pose OFFSET_1;
    public static double INTERVAL = 0;//inch
    public static Pose AIM_BLUE_LEFT_1= new Pose(GAME_FIELD_LENGTH_INCH - 57.5 - INTERVAL, 53);
    public static Pose AIM_BLUE_LEFT_2 = new Pose(GAME_FIELD_LENGTH_INCH - 57.5 + INTERVAL, 53);
    public static Pose AIM_BLUE_RIGHT_1 = new Pose(GAME_FIELD_LENGTH_INCH - 57.5 - INTERVAL, GAME_FIELD_LENGTH_INCH - 53);
    public static Pose AIM_BLUE_RIGHT_2 =  new Pose(GAME_FIELD_LENGTH_INCH - 57.5 + INTERVAL, GAME_FIELD_LENGTH_INCH - 53);
    public static Pose AIM_RED_LEFT_1= new Pose(57.5 - INTERVAL, GAME_FIELD_LENGTH_INCH-53);
    public static Pose AIM_RED_LEFT_2 = new Pose( 57.5 + INTERVAL, GAME_FIELD_LENGTH_INCH -53);
    public static Pose AIM_RED_RIGHT_1 = new Pose( 57.5 - INTERVAL, 53);
    public static Pose AIM_RED_RIGHT_2 = new Pose(57.5 + INTERVAL, 53);
    public double currentVoltage;
    private double currentTargetVelocity;//velocity that is currently being sent to the motors
    private double shootingTargetVelocity;//desired velocity for shooting (not default velocity)
    boolean useDefaultVelocity = false; //set it to true initally
    private Telemetry.Line startLine;
    private Telemetry.Item stateTelemetry;
    private Telemetry.Item fiberDuration;
    private Telemetry.Line endBreakLine;
    Mode off;
    AimCalculator aimCalculator;
    public static double DEFAULT_TOLERANCE = 50;
    Channel<Angle> targetHeadingChannel;

    //Express Constants in terms of lines (array of 4): (m1, b1, m2, b2)
    //This is for close side, far side is just the opposite but uses the same constants
    public static double[] WITHIN_SHOOTING_RANGE = new double[]{1, 10, -1, 154};
    public static double DEFAULT_VELOCITY = 800; // ticks/sec -> this is the velocity the shooter will go to when we don't need to shoot
    public static double angle1Rad;
    public static double deltaY;
    public static double deltaX;
    //handle cache here

    public static final long CACHE_DURATION_NANOS = 15_000_000L;
    private long nextNanos = System.nanoTime();

    public Shooter(Context ctx){
        startLine = ctx.telemetry().addLine("Shooter");
        stateTelemetry = ctx.telemetry().addData("State", "unknown");
        fiberDuration = ctx.telemetry().addData("Fiber Duration(s)", "unknown");
        endBreakLine = ctx.telemetry().addLine("-----------------------");
        aimCalculator = new AimCalculator();

        shooterLeft = new MotorEx(ctx.hardwareMap(), ConfigNames.shooterLeft);
        shooterRight = new MotorEx(ctx.hardwareMap(), ConfigNames.shooterRight);
        shooterLeft.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setInverted(false);//need to invert one of them first
        shooterLeft.setInverted(true);
        hoodServo = new ServoEx(ctx.hardwareMap(), ConfigNames.hoodServo);
        hoodServo.setInverted(HOOD_SERVO_INVERTED);


        if(usePIDCoefficients){
            shooterLeft.setVeloCoefficients(pidCoefficients[0], pidCoefficients[1], pidCoefficients[2]);
        }
        if(useFeedforwardCoefficients){
            shooterLeft.setFeedforwardCoefficients(feedforwardCoefficients[0], feedforwardCoefficients[1], feedforwardCoefficients[2]);
        }
        shooterLeft.setCachingTolerance(0);
        shooterRight.setCachingTolerance(0);

        //only left needs encoder, right sets to the same ouptut

        off = mode(self -> {
//            setHood(HOOD_DEFAULT);
            shooterLeft.setRunMode(Motor.RunMode.RawPower);
            shooterRight.setRunMode(Motor.RunMode.RawPower);

            shooterLeft.set(0);
            shooterRight.set(0);

            stateTelemetry.setValue("off");
            return self;
        });
    }


    @Config
    public static class AimCalculator{
        public InterpLUT distToVel;
        public InterpLUT distToKCorrection;
        public InterpLUT distToHoodPos;
        public static double[] distances =           new double[]{20,   30,   40,   50,   60,   70,  80};
        public static double[] velocities =          new double[]{1400, 1420, 1440, 1480, 1520, 1550, 1600};
        public static double[] velCorrectionFactor = new double[]{0.4, 0.5, 0.6,  0.54, 0.85, 0.9,  0.96}; // take time in the air and then subtract a bit
        public static double[] hoodPositions =       new double[]{0.5, 0.5,  0.5,  0.5,  0.5, 0.5,  0.5};
        public static int iterations = 10;
        public static double robotHeadingAimCorrectionFactor = 0;
        public AimCalculator() {
            distToVel = new InterpLUT();
            distToKCorrection = new InterpLUT();
            distToHoodPos = new InterpLUT();
            for (int i = 0; i < distances.length; i++) {
                distToVel.add(distances[i], velocities[i]);
                distToKCorrection.add(distances[i], velCorrectionFactor[i]);
                distToHoodPos.add(distances[i], hoodPositions[i]);
            }
            distToVel.createLUT();
            distToKCorrection.createLUT();
            distToHoodPos.createLUT();
        }


        //reference code: madness last year repo(TwoWheelShooter2 class) https://github.com/MidKnightMadness/MidknightMadnessDecode25-26/settings/access
        //Ryan double check the math/vector logic
        /**
         * Calculate target powers and heading.<br>
         * Algorithm:<br>
         * 1. Act like you're aiming for a distance d<br>
         * 2. Simulate error for shooting with distance d, making sure the parallel component of the error is 0<br>
         * 3. Update d by adding the error<br>
         * 4. Repeat steps 1-3 to iterative refine d
         * @param pose     The robot pose
         * @param velocity The robot velocity
         * @return velocity, heading
         */
        public double[] targetPowersHeading(Pose pose, Vector velocity, Pose targetPose) {
            Vector2D gap = targetPose.minus(pose).toVector2D();
            Vector2D dirParallel = gap.normalized();
            Vector2D dirPerp = dirParallel.rotate(-Math.PI / 2);
            double velParallel = velocity.dot(dirParallel.toVector()); // component parallel to line from robot to target pose
            double velPerp = velocity.dot(dirPerp.toVector()); // left is negative, right is positive

            double realDist = targetPose.distance(pose);
            double targetDist = realDist;
            double headingCorrection = 0;
            for (int i = 0; i < iterations; i++) {
                // Steps 1-2: simulation
                targetDist = MathUtils.clamp(targetDist, distances[0]+0.01, distances[distances.length - 1]-0.01); // find a better way later
                double kCorr = distToKCorrection.get(targetDist);
                double predict = targetDist + kCorr * velParallel;
                double predictPerp = kCorr * velPerp;
                double predictParallel = Math.sqrt(
                        Math.max(0, predict * predict - predictPerp * predictPerp)
                );
                headingCorrection = Math.atan2(predictPerp, predictParallel);
                // Steps 3-4: error and update
                double distanceIdeal = predictParallel != 0 ? (realDist / predictParallel) * predict : realDist;//changed for divide by zero error
                // d + correction + error = ideal d
                // (d + error) + correction = ideal d, update d += error
                targetDist += distanceIdeal - predict;
            }

            targetDist = MathUtils.clamp(targetDist, distances[0]+0.01, distances[distances.length - 1]-0.01); // find a better way later

            return new double[]{
                    distToVel.get(targetDist),
                    getShootHeadingTurret(pose, targetPose, new Pose(0, 0, 0)),
                    distToHoodPos.get(targetDist)
            };
        }

    }

    public Mode lutSOTMMode(
            Alliance alliance,
            HiveTargetSide side
        ){
        return entranceMode(
                self -> {
                    shooterLeft.setRunMode(Motor.RunMode.VelocityControl);
                    shooterRight.setRunMode(Motor.RunMode.RawPower);
                    stateTelemetry.setValue("LUT SOTM (" + alliance + " " + side);
                    updateTelemetryAll();
                },
                self -> {//used so that if it switches mode, it performs second block logic
                    updateTelemetryAll();
                    MotionState motionState = motionStates.query();//query to keep for now
                    if(motionState != null) {
                        Pose robotPose = motionState.pose();
                        Pose targetShootPose = getPose1(alliance, side);

                            double[] solution = aimCalculator.targetPowersHeading(robotPose, motionState.velocity().toVector(), targetShootPose);
                            double targetVelocity = solution[0];

                            //pass in current voltage as long as value is valid
                            shootingTargetVelocity = targetVelocity; // need to update
                            currentTargetVelocity = useDefaultVelocity ? DEFAULT_VELOCITY : targetVelocity;

                            if(targetHeadingChannel != null) {
                                targetHeadingChannel.send(Angle.fromRadians(solution[1]));//send target heading over through channel
                            }
                            setShooter(currentTargetVelocity);
//                            setHood(solution[2]); //set hood servo position

                        }
                        return self;
                }
        );
    }

    //rad
    public static double getTargetAngle(Pose position, Pose target) {
        deltaY = target.y() - position.y();
        deltaX = target.x() - position.x();
//        double heading = Math.atan2(deltaY, deltaX);
//        return MathFunctions.normAngle0To2PI(heading);
        return Math.atan2(deltaY, deltaX);
    }
    //rad

    public static double getShootHeadingTurret(Pose robotPose, Pose targetPose1, Pose targetPose2) {
        //control point angles (-pi to pi)
        double angle1 = Math.atan2(
                targetPose1.y() - robotPose.y(),
                targetPose1.x() - robotPose.x()
        );

        double angle2 = Math.atan2(
                targetPose2.y() - robotPose.y(),
                targetPose2.x() - robotPose.x()
        );

        //Convert to Pedro's field-heading convention
        angle1 = MathFunctions.normAngle0To2PI(angle1);
        angle2 = MathFunctions.normAngle0To2PI(angle2);

        double angleDifference =
                MathFunctions.normalizeAngle(angle2 - angle1);

        double averagedFieldBearing =
                MathFunctions.normAngle0To2PI(
                        angle1 + angleDifference / 2.0
                );

        //robotpose heading also in 0 to 2pi, -> convert delta theta to -PI to PI, thats the turret
        double deltaTheta = MathFunctions.normalizeAngle(averagedFieldBearing - robotPose.heading());

        //this final angle is intake-relative turret angle (what angle should the turret go to, assuming 0 is same dir as intake for the turret)
        return MathFunctions.normalizeAngle(deltaTheta + deltaTheta * AimCalculator.robotHeadingAimCorrectionFactor);
    }
    public void lutSOTM(Alliance alliance, HiveTargetSide side){
        switchTo(lutSOTMMode(alliance, side));
    }
    public void setHood(double pos){
        hoodServo.set(pos);
    }

    //two channels used: one for the target heading(to go to turret or save) & one for velocity status
    public Mode lutStaticMode(
              Alliance alliance,
              HiveTargetSide side
        ){
        return entranceMode(
                self -> {
                    shooterLeft.setRunMode(Motor.RunMode.VelocityControl);
                    shooterRight.setRunMode(Motor.RunMode.RawPower);
                    stateTelemetry.setValue("LUT Static (" + alliance + " " + side);
                    updateTelemetryAll();
                },
                self -> {
                    updateTelemetryAll();
                    MotionState motionState = motionStates.query();
                    if(motionState != null) {
                        Pose robotPose = motionState.pose();
                        Pose control1 = getPose1(alliance, side);
                        Pose control2 = getPose2(alliance, side);

                        distanceFromGoal = MathUtils.clamp(
                                (robotPose.distance(control1) + robotPose.distance(control2)) / 2.0,
                                AimCalculator.distances[0],
                                AimCalculator.distances[AimCalculator.distances.length - 1]
                        );

                        double targetVelocity = aimCalculator.distToVel.get(distanceFromGoal);
                        shootingTargetVelocity = targetVelocity; // need to update
                        currentTargetVelocity = useDefaultVelocity ? DEFAULT_VELOCITY : targetVelocity;
                        if(targetHeadingChannel != null) {
                            Angle targetHeading1 = Angle.fromRadians(getShootHeadingTurret(robotPose, control1, control2));
                            //intake -PI to PI relative angle
                            targetHeadingChannel.send(targetHeading1.wrap());
                        }
                        //pass in current voltage as long as value is valid
                        setShooter(currentTargetVelocity);
    //                    setHood(aimCalculator.distToHoodPos.get(distanceFromGoal)); //set hood servo position

                    }
                    return self;
            }
        );
    }

    public void lutStatic(Alliance alliance, HiveTargetSide side){
        switchTo(lutStaticMode(alliance, side));
    }

    @NonNull
    @Override
    protected Mode init() {
        return off;
    }


    private void setShooter(double currentTargetVelocity){
        //handle caching here instead of in the motor
        long now = System.nanoTime();
        if (now >= nextNanos) {
            shooterLeft.set(
                    currentTargetVelocity,
                    currentVoltage > 0 ? currentVoltage : MotorEx.REFERENCE_VOLTAGE
            );
            shooterRight.setPowerUncached(shooterLeft.getLastPower());
            nextNanos = System.nanoTime() + CACHE_DURATION_NANOS;
        }

    }
    private Mode fixedVelocityMode(double targetVelocity, double hoodPosition){
        currentTargetVelocity = targetVelocity;
        return entranceMode(
                self -> {
                    stateTelemetry.setValue("Fixed Velocity (" + targetVelocity + ")");
                    updateTelemetryAll();
                },
                self -> {
                    updateTelemetryAll();
                    shooterLeft.setRunMode(MotorEx.RunMode.VelocityControl);
                    shooterRight.setRunMode(MotorEx.RunMode.RawPower);
                    shootingTargetVelocity = targetVelocity; // need to update
                    currentTargetVelocity = useDefaultVelocity ? DEFAULT_VELOCITY : targetVelocity;
                    setShooter(currentTargetVelocity);
                    setHood(hoodPosition);
                    return self;
                }
        );
    }

    private Mode fixedVelocityMode(double targetVelocity, boolean setHoodDefault){
        currentTargetVelocity = targetVelocity;
        return entranceMode(
                self -> {
                    stateTelemetry.setValue("Fixed Velocity (" + targetVelocity + ")");
                    updateTelemetryAll();
                },
                self -> {
                    updateTelemetryAll();
                    shooterLeft.setRunMode(Motor.RunMode.VelocityControl);
                    shooterRight.setRunMode(Motor.RunMode.RawPower);
                    shootingTargetVelocity = targetVelocity; // need to update
                    currentTargetVelocity = useDefaultVelocity ? DEFAULT_VELOCITY : targetVelocity;
                    setShooter(currentTargetVelocity);
                    if (setHoodDefault) {
                        setHood(HOOD_DEFAULT);
                    }
                    return self;
                }
        );
    }

    //this will be the channel that the target heading gets sent over to
    public void setHeadingChannel(Channel<Angle> channel){
        targetHeadingChannel = channel;
    }

    public void fixedVelocity(double targetVelocity, boolean setHoodDefault) {
        switchTo(fixedVelocityMode(targetVelocity, setHoodDefault));//if result channel is null, it will pass in null to third parameter
    }

    public void fixedVelocity(double targetVelocity, double hoodPosition) {
        switchTo(fixedVelocityMode(targetVelocity, hoodPosition));//if result channel is null, it will pass in null to third parameter
    }



    private Mode fixedPowerMode(double power){//parametrized so it keeps holding the velocity
        return entranceMode(
                from -> {
                    double clampedPower = Math.max(Math.min(power, 1), 0);
                    stateTelemetry.setValue("Fixed Power (" + power + " -> " + clampedPower +")");
                    updateTelemetryAll();
                    shooterLeft.setRunMode(Motor.RunMode.RawPower);
                    shooterRight.setRunMode(Motor.RunMode.RawPower);
                    shooterLeft.set(clampedPower);
                    shooterRight.set(clampedPower);
//                    setHood(hoodP);
                }
        );
    }


    public void fixedPower(double power){
        switchTo(fixedPowerMode(power));
    }

    public void off(){
        switchTo(off);
    }

    public Pose getPose1(Alliance alliance, HiveTargetSide side){
        if(alliance == Alliance.BLUE){
            return side == HiveTargetSide.Right ? AIM_BLUE_RIGHT_1 : AIM_BLUE_LEFT_1;
        } else{
            return side == HiveTargetSide.Right ? AIM_RED_RIGHT_1 : AIM_RED_LEFT_1;
        }
    }

    public Pose getPose2(Alliance alliance, HiveTargetSide side){
        if(alliance == Alliance.BLUE){
            return side == HiveTargetSide.Right ? AIM_BLUE_RIGHT_2 : AIM_BLUE_LEFT_2;
        } else{
            return side == HiveTargetSide.Right ? AIM_RED_RIGHT_2 : AIM_RED_LEFT_2;
        }
    }

    public double getVelocity(){//returns velocity in ticks/sec
        return shooterLeft.getCorrectedVelocity();//need to check that this method works correctly
    }

    public double getError(double targetVelocity){//keep sign here
        return getVelocity() - targetVelocity;
    }
    public double getError(){//keep sign here
        return getVelocity() - shootingTargetVelocity;
    }

    public void updateVoltage(double voltage){
        this.currentVoltage = voltage;
    }



    //Conditions to start shooting automatically: 1) atVelocity && inside the zone
    public boolean isAtVelocity(double targetVelocity, double tolerance){//an invalid tolerance assumed to be no tolerance
        if(tolerance != 0) {
            return Math.abs(getVelocity() - targetVelocity) <= Math.abs(tolerance);
        } return true;
    }

    // Checks against currently commanded velocity(including default)
    public boolean isAtCurrentTargetVelocity(double tolerance) {
        return isAtVelocity(currentTargetVelocity, tolerance);
    }

    // Checks against calculated shooting velocity(not includign default)
    public boolean isAtShootingTargetVelocity(double tolerance) {
        return isAtVelocity(shootingTargetVelocity, tolerance);
    }

    //pass in side you're shooting from
    //if close side, it has to be less than both of the lines
    //if far side, it has to be greater than boht of the lines
    public boolean isValidShootPosition(HiveTargetSide side){
        MotionState motionState = motionStates.query();
        if(motionState == null) return false;
        Pose robotPose = motionState.pose();
        if(side == HiveTargetSide.Right){
            if(robotPose.y() <= (WITHIN_SHOOTING_RANGE[0] * robotPose.x() + WITHIN_SHOOTING_RANGE[1]) && robotPose.y() <= (WITHIN_SHOOTING_RANGE[2] * robotPose.x() + WITHIN_SHOOTING_RANGE[3])){
                return true;
            }
        } else{//SIDE.FAR
            if(robotPose.y() >= (WITHIN_SHOOTING_RANGE[0] * robotPose.x() + WITHIN_SHOOTING_RANGE[1]) && robotPose.y() >= (WITHIN_SHOOTING_RANGE[2] * robotPose.x() + WITHIN_SHOOTING_RANGE[3])){
                return true;
            }
        }
        return false;
    }


    public void setUseDefaultVelocity(boolean useDefault){
        this.useDefaultVelocity = useDefault;
    }

    public double getCurrentTargetVelocity(){//includes default velocity
        return currentTargetVelocity;
    }

    public double getShootingTargetVelocity(){//does not include default velocity
        return shootingTargetVelocity;
    }


    public void sendMotionState(MotionState motionState){
         motionStates.send(motionState);
    }

    public void updateTelemetryAll(){
        fiberDuration.setValue(fiber().getPollDurationSeconds());
    }
}
