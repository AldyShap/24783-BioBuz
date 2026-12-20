
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.subsystems.Turret;
import org.junit.Before;
import org.junit.Test;

import static org.mockito.Mockito.*;

public class TurretSybsystemTest {

    private DcMotor motor;
    private Turret turret;

    @Before
    public void setUp() {
        motor = mock(DcMotor.class);

        // Пока тестируем только логику вращения.
        turret = new Turret(motor);
    }

    @Test
    public void rotateTurret_shouldSetPositivePower() {
        when(motor.getCurrentPosition()).thenReturn(0);

        turret.rotateTurret(0.5);

        verify(motor).setPower(0.5);
    }

    @Test
    public void rotateTurret_shouldSetNegativePower() {
        when(motor.getCurrentPosition()).thenReturn(0);

        turret.rotateTurret(-0.5);

        verify(motor).setPower(-0.5);
    }

    @Test
    public void rotateTurret_shouldStopAtMaxTicks() {
        when(motor.getCurrentPosition()).thenReturn(327);

        turret.rotateTurret(0.5);

        verify(motor).setPower(0.0);
    }

    @Test
    public void rotateTurret_shouldStopAtMinTicks() {
        when(motor.getCurrentPosition()).thenReturn(-327);

        turret.rotateTurret(-0.5);

        verify(motor).setPower(0.0);
    }

    @Test
    public void getTurretAngle_shouldCalculateAngle() {
        when(motor.getCurrentPosition()).thenReturn(145);

        double angle = turret.getTurretAngle();

        org.junit.Assert.assertEquals(
                145.0 * 360.0 / (145.1 * 6.0),
                angle,
                0.001
        );
    }
}
