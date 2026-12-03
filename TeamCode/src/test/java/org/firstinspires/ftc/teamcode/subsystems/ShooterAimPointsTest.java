package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.game.HiveTargetSide;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertSame;

class ShooterAimPointsTest {
    @Test
    void hiveTiltSelectsBothAimPointsInTheSharedFrame() {
        assertSame(ShooterSystem.AIM_LEFT_1, ShooterSystem.getPose1(HiveTargetSide.Left));
        assertSame(ShooterSystem.AIM_LEFT_2, ShooterSystem.getPose2(HiveTargetSide.Left));
        assertSame(ShooterSystem.AIM_RIGHT_1, ShooterSystem.getPose1(HiveTargetSide.Right));
        assertSame(ShooterSystem.AIM_RIGHT_2, ShooterSystem.getPose2(HiveTargetSide.Right));
    }
}
