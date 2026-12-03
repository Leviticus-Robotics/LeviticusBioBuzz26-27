package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertSame;

class ShooterAimPointsTest {
    @Test
    void hiveTiltSelectsBothAimPointsInTheSharedFrame() {
        assertSame(Shooter.AIM_LEFT_1, Shooter.getPose1(HiveTargetSide.Left));
        assertSame(Shooter.AIM_LEFT_2, Shooter.getPose2(HiveTargetSide.Left));
        assertSame(Shooter.AIM_RIGHT_1, Shooter.getPose1(HiveTargetSide.Right));
        assertSame(Shooter.AIM_RIGHT_2, Shooter.getPose2(HiveTargetSide.Right));
    }
}
