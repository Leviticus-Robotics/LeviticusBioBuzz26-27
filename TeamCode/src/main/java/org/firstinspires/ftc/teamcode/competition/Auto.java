package org.firstinspires.ftc.teamcode.competition;

import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.exec;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.expression;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.ifThen;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.loop;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.noop;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.seconds;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.sequence;
import static dev.frozenmilk.dairy.mercurial.continuations.Continuations.waitFor;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.R;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.firstinspires.ftc.teamcode.robot.RobotAutonomous;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import dev.frozenmilk.dairy.mercurial.ftc.MercurialFTC;

@Config
public class Auto {

    public static double transferTargetVelocity = 2000;
    public static double shootingTolerance = 50;//ticks per second
    public static double turretToleranceRad = Math.toRadians(5);
    public static MercurialFTC.RegisterableProgram auto(Pose startPose, Alliance alliance, HiveTargetSide startSide) {
        return MercurialFTC.autonomous(ctx -> {
                    RobotAutonomous r = new RobotAutonomous(ctx, startSide, alliance);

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

                    class AssitedShooting{
                        boolean waitingCriteria = false;
                        boolean readyWait = false;
                        boolean feeding = false;
                    }

                    AssitedShooting assistedShootingSettings = new AssitedShooting();


                    ctx.waitForStart();
                    r.shooter.lutStatic(alliance, startSide);
                    r.turret.setTrackingModeSync(false);


                    //handle the automatic setdefault velocity
                    loop(
                            ifThen(
                                    () -> assistedShootingSettings.waitingCriteria
                                            || r.ballCounter.totalBalls() > 1
                                            || r.transferGate.openPosition,
                                    exec(()-> r.shooter.setUseDefaultVelocity(false)),
                                    exec(()-> r.shooter.setUseDefaultVelocity(true))
                            )
                    );

                    loop(
                            //handles the shooter default velocity to turn off default if more than 1 ball
                            //doing assisted shooting or open gate
                            sequence(
                                    ifThen(
                                            ()-> assistedShootingSettings.waitingCriteria
                                                    && !assistedShootingSettings.feeding
                                                    && !assistedShootingSettings.readyWait
                                                    && r.shooter.isAtShootingTargetVelocity(shootingTolerance)
                                                    && r.turret.isAtAngle(turretToleranceRad)
                                                    && r.shooter.isValidShootPosition(r.hiveSideHelper.getSide()),
                                            exec(()->{
                                                        assistedShootingSettings.readyWait = true;
                                                        r.transferGate.setOpen();
                                                        waitFor.bind(seconds(0.20));
                                                    }
                                            )
                                    ),
                                    ifThen(
                                            () ->   assistedShootingSettings.waitingCriteria
                                                    && assistedShootingSettings.readyWait
                                                    && !assistedShootingSettings.feeding,
                                            exec(()-> {
                                                assistedShootingSettings.feeding = true;
                                                r.transfer.fixedVelocity(transferTargetVelocity);
                                                r.intake.fixedPower(1);
                                            })
                                    )
                            )).spawnable().spawnLink();



                    ctx.dropToScheduler();

                    return null;
                }
        );
    }
}
