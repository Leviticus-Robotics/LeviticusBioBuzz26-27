package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathTracker;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.Constants;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.hardware.pid.PoseDriveCalculator;
import org.jetbrains.annotations.NotNull;
import org.firstinspires.ftc.teamcode.localization.prediction.ControlInput;
import org.firstinspires.ftc.teamcode.localization.pedro.FusionMecanumDrivetrain;

import java.util.function.Supplier;

import dev.frozenmilk.dairy.mercurial.Mercurial;
import dev.frozenmilk.dairy.mercurial.continuations.Continuation;
import dev.frozenmilk.dairy.mercurial.continuations.Continuations;
import dev.frozenmilk.dairy.mercurial.environments.Reference;
import dev.frozenmilk.dairy.mercurial.ftc.Context;
import dev.frozenmilk.dairy.mercurial.pedro.MercurialFollower;
import dev.frozenmilk.dairy.mercurial.processes.Channel;
import dev.frozenmilk.dairy.mercurial.processes.EventManager;
import dev.frozenmilk.dairy.mercurial.processes.SwitchedStateMachine;
import dev.frozenmilk.dairy.mercurial.processes.Timer;
import kotlin.time.TimeMark;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.expression;

/** Drivetrain
 *  FieldCentric, robotCentric driving modes
 *  Robot Holding / Path Following modes
 *  Uses: 4 Motors
 */
public class Drivetrain extends SwitchedStateMachine {
    //check Mercuiral GitHub, most of the code the same, added timeouts for follow paths
    private final MercurialFollower follower;
    private final FusionMecanumDrivetrain innerDrivetrain;
    private final PoseDriveCalculator poseDriveCalculator;
    private Channel<MotionState> motionStates = linkedSingleChannel();//handle localization input
    private Channel<DrivePowers> drivePowers = linkedSingleChannel();//handle drive inputs
    //linked single channel so that if the state machine stops, the channel closes automatically
    //attached to the state machine fiber

    private Telemetry.Item stateTelemetry;
    private Telemetry.Line endBreakLine;
    Mode idle;
    Mode robotCentric;
    Mode fieldCentric;

    public Drivetrain(Context ctx){
        this(ctx, new FusionMecanumDrivetrain(ctx.hardwareMap(), Constants.driveConfig));
    }

    public Drivetrain(Context ctx, FusionMecanumDrivetrain drivetrain){
        if (drivetrain == null) throw new IllegalArgumentException("drivetrain is null");
        innerDrivetrain = drivetrain;
        follower = Constants.createFollower(drivetrain);
        poseDriveCalculator = new PoseDriveCalculator();
        stateTelemetry = ctx.telemetry().addData("Drivetrain/State", "unknown");//can't use normal telemetry
        endBreakLine = ctx.telemetry().addLine("-----------------------");
        //enter idle mode when start
        idle = mode(self -> {
            follower.idle();
            stateTelemetry.setValue("idle");
            return self;
        });

        robotCentric = mode(self -> {
            DrivePowers powers = drivePowers.poll();
            if(powers != null){
                follower.manual(powers);//tell the follower to drive w/ field centric powers
            }
            stateTelemetry.setValue("Robot Centric");
            return self;
        });

        // field centric uses the most recent motion state data to drive the robot
        fieldCentric = mode(self -> {
            stateTelemetry.setValue("field centric");
            // consume the next inputs from the driver
            DrivePowers input = drivePowers.poll();
            // we only query motion states, which doesn't remove the data
            MotionState motionState = motionStates.query();

            if (input != null && motionState != null) {
                // calculate the field centric inputs
                DrivePowers fieldCentricInput = ManualDrive.fieldCentric(
                        input,
                        motionState.pose().heading()
                );
                // drive!
                follower.manual(fieldCentricInput);
            }

            return self;
        });
    }

    @NonNull
    @Override
    protected Mode init() {
        return idle;
    }

    // public api

    public FusionMecanumDrivetrain getInnerDrivetrain() {
        return innerDrivetrain;
    }

    public void sendPowers(DrivePowers powers) {
        drivePowers.send(powers);
    }

    public void sendPowers(double forward, double strafe, double turn) {
        drivePowers.send(new DrivePowers(forward, strafe, turn));
    }

    public void sendMotionState(MotionState motionState) {
        motionStates.send(motionState);
    }

    public void robotCentric() {
        switchTo(robotCentric);
    }

    public void fieldCentric() {
        switchTo(fieldCentric);
    }

    public void idle() {
        switchTo(idle);
    }

    public void holdPose(Pose pose) {
        switchTo(holdPoseMode(pose));
    }

    public void followPathAsync(Path path, boolean holdEnd, Channel<FollowResult> resultChannel) {
        switchTo(followPathMode(holdEnd, path, resultChannel));
    }

    public void followPathAsync(Path path, boolean holdEnd) {
        followPathAsync(path, holdEnd, null);
    }

    public Continuation.Builder<FollowResult> followPathSync(Path path, boolean holdEnd) {
        return followPathSync(() -> path, holdEnd);
    }

    public Continuation.Builder<FollowResult> followPathSync(Supplier<Path> path, boolean holdEnd) {
        return expression((scope, self) -> {
            // local channel variable
            Reference.O<Channel<FollowResult>> channel = scope.o(Channel::single);
            // run async
            scope.runExec(() -> followPathAsync(path.get(), holdEnd, channel.get()));

            // wait for a response
            return Continuations.<FollowResult>receive().receive(channel);
        });
    }

    // parametric modes

    private Mode pidMode(TimeMark timeMark, Pose pose, double targetPower) {
        return mode(self -> {
            stateTelemetry.setValue("pid mode (constant power)");
            MotionState motionState = motionStates.poll();
            if (motionState == null) return self;

            DrivePowers powers = poseDriveCalculator.pid(motionState.pose(), pose, targetPower);
            follower.manual(powers);
            TimeMark newTimeMark = Mercurial.timeSource().markNow();
            return pidMode(newTimeMark, pose, targetPower);
        });
    }

    public void pid(Pose pose, double targetPower) {
        switchTo(pidMode(null, pose, targetPower));
    }

    private Mode holdPoseMode(TimeMark timeMark, Pose pose) {
        return mode(self -> {
            stateTelemetry.setValue("holding pose");
            // we poll the motion state,
            // so that we only update when a new motion state arrives
            MotionState motionState = motionStates.poll();

            // if there is a new motion state
            if (motionState != null) {
                // we calculate an update
                TimeMark nextTimeMark = follower.hold(
                        pose,
                        true,
                        motionState,
                        timeMark
                );
                return holdPoseMode(nextTimeMark, pose);
            }

            return self;
        });
    }

    private Mode holdPoseMode(Pose pose) {
        return holdPoseMode(null, pose);
    }

    private Mode followPathMode(
            TimeMark timeMark,
            boolean holdEnd,
            PathTracker tracker,
            Channel<FollowResult> resultChannel
    ) {
        return egressMode(
                self -> {
                    stateTelemetry.setValue("following path");
                    // we poll the motion state,
                    // so that we only update when a new motion state arrives
                    MotionState motionState = motionStates.poll();
                    if (motionState != null) {
                        TimeMark nextTimeMark = follower.follow(
                                tracker,
                                motionState,
                                timeMark
                        );
                        // follower.follow will return null when its finished
                        if (nextTimeMark == null) {
                            // tell the awaiting process to move on!
                            if (resultChannel != null) resultChannel.sendIfEmpty(FollowResult.Ok);
                            // if hold end, move to holding the end
                            if (holdEnd) return holdPoseMode(tracker.endPose());
                                // or idle
                            else return idle;
                        }
                        // if we're not finished, move to the next state
                        else return followPathMode(
                                nextTimeMark,
                                holdEnd,
                                tracker,
                                resultChannel
                        );
                    }
                    return self;
                },
                toMode -> {
                    // this function gets run when we exit following due to a switch
                    if (resultChannel != null) resultChannel.sendIfEmpty(FollowResult.Cancelled);
                    // make sure to release the tracker
                    tracker.release();
                }
        );
    }

    private Mode followPathMode(
            boolean holdEnd,
            Path path,
            Channel<FollowResult> resultChannel
    ) {
        return followPathMode(null, holdEnd, new PathTracker(path), resultChannel);
    }

    // you might want to add more results, like timeouts
    public enum FollowResult {
        Ok,
        Cancelled,
    }
}
