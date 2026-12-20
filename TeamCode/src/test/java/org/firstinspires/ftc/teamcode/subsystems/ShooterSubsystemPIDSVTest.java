
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.subsystems.ShooterPIDSV;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

public class ShooterSubsystemPIDSVTest {

    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;
    private VoltageSensor batteryVoltage;
    private ShooterPIDSV shooter;

    private static final double TICKS_PER_REV = 28.0;
    private static final double RPM_TOLERANCE = 100.0;

    @Before
    public void setUp() {
        shooterLeft = mock(DcMotorEx.class);
        shooterRight = mock(DcMotorEx.class);
        batteryVoltage = mock(VoltageSensor.class);

        // Требуется конструктор ShooterPIDSV(DcMotorEx, DcMotorEx, VoltageSensor)
        shooter = new ShooterPIDSV(
                shooterLeft,
                shooterRight,
                batteryVoltage
        );

        when(batteryVoltage.getVoltage()).thenReturn(12.0);
    }

    private double rpmToTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    @Test
    public void setRPM_shouldSetTargetRPM() {
        shooter.setRPM(3500.0);

        assertEquals(3500.0, shooter.getTargetRPM(), 0.001);
    }

    @Test
    public void getRPM_shouldConvertVelocityToRPM() {
        when(shooterLeft.getVelocity())
                .thenReturn(rpmToTicksPerSecond(3000.0));

        assertEquals(3000.0, shooter.getRPM(), 0.001);
    }

    @Test
    public void isReady_shouldReturnTrueWithinTolerance() {
        shooter.setRPM(3000.0);

        when(shooterLeft.getVelocity())
                .thenReturn(rpmToTicksPerSecond(2950.0));

        shooter.update();

        assertTrue(shooter.isReady());
    }

    @Test
    public void isReady_shouldReturnFalseOutsideTolerance() {
        shooter.setRPM(3000.0);

        when(shooterLeft.getVelocity())
                .thenReturn(rpmToTicksPerSecond(2890.0));

        shooter.update();

        assertFalse(shooter.isReady());
    }

    @Test
    public void update_shouldApplySamePowerToBothMotors() {
        shooter.setRPM(3000.0);

        when(shooterLeft.getVelocity())
                .thenReturn(rpmToTicksPerSecond(3000.0));

        shooter.update();

        verify(shooterLeft).setPower(anyDouble());
        verify(shooterRight).setPower(anyDouble());

        assertEquals(
                shooterLeftPower(),
                shooter.getCurrentPower(),
                0.001
        );
    }

    private double shooterLeftPower() {
        // PIDSV output at currentRPM = targetRPM = 3000, voltage = 12V:
        // feedforward = 0.000225 * 3000 = 0.675
        // kS = 0.05
        // feedback = 0
        return 0.725;
    }

    @Test
    public void update_shouldCompensateForLowVoltage() {
        shooter.setRPM(3000.0);

        when(shooterLeft.getVelocity())
                .thenReturn(rpmToTicksPerSecond(3000.0));

        when(batteryVoltage.getVoltage()).thenReturn(6.0);

        shooter.update();

        // 0.725 * (12 / 6) = 1.45, clamp -> 1.0
        assertEquals(1.0, shooter.getCurrentPower(), 0.001);

        verify(shooterLeft).setPower(1.0);
        verify(shooterRight).setPower(1.0);
    }

    @Test
    public void stop_shouldSetTargetAndMotorPowerToZero() {
        shooter.setRPM(3000.0);

        shooter.stop();

        assertEquals(0.0, shooter.getTargetRPM(), 0.001);
        assertEquals(0.0, shooter.getCurrentPower(), 0.001);

        verify(shooterLeft).setPower(0.0);
        verify(shooterRight).setPower(0.0);
    }

    @Test
    public void getBatteryVoltage_shouldReturnVoltage() {
        when(batteryVoltage.getVoltage()).thenReturn(11.5);

        assertEquals(11.5, shooter.getBatteryVoltage(), 0.001);
    }

    @Test
    public void getCurrentPower_shouldReturnLastPower() {
        shooter.setRPM(3000.0);

        when(shooterLeft.getVelocity())
                .thenReturn(rpmToTicksPerSecond(3000.0));

        shooter.update();

        assertEquals(0.725, shooter.getCurrentPower(), 0.001);
    }
}
