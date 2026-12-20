
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.subsystems.Shooter;
import org.junit.Before;
import org.junit.Test;
import org.mockito.ArgumentCaptor;

import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

public class ShooterSubsystemTest {

    private DcMotorEx leftMotor;
    private DcMotorEx rightMotor;
    private VoltageSensor voltageSensor;
    private Shooter shooter;

    @Before
    public void setUp() {
        leftMotor = mock(DcMotorEx.class);
        rightMotor = mock(DcMotorEx.class);
        voltageSensor = mock(VoltageSensor.class);

        shooter = new Shooter(
                leftMotor,
                rightMotor,
                voltageSensor
        );
    }

    @Test
    public void setRPM_shouldSetVelocityOnBothMotors() {
        shooter.setRPM();

        // 3000 RPM * 28 ticks / 60 = 1400 ticks/s
        verify(leftMotor).setVelocity(1400.0);
        verify(rightMotor).setVelocity(1400.0);
    }

    @Test
    public void getRPM_shouldReturnCorrectRPM() {
        when(leftMotor.getVelocity()).thenReturn(1400.0);

        double rpm = shooter.getRPM();

        assertEquals(3000.0, rpm, 0.001);
    }

    @Test
    public void isReady_shouldReturnTrueWhenRPMIsWithinTolerance() {
        when(leftMotor.getVelocity()).thenReturn(1400.0);

        assertTrue(shooter.isReady());
    }

    @Test
    public void isReady_shouldReturnFalseWhenRPMIsOutsideTolerance() {
        // 2800 RPM
        when(leftMotor.getVelocity()).thenReturn(
                2800.0 * 28.0 / 60.0
        );

        assertFalse(shooter.isReady());
    }

    @Test
    public void stop_shouldStopBothMotors() {
        shooter.stop();

        verify(leftMotor).setVelocity(0.0);
        verify(rightMotor).setVelocity(0.0);
    }

    @Test
    public void voltageCompensation_shouldUpdateFWhenVoltageDrops() {
        when(voltageSensor.getVoltage()).thenReturn(10.0);

        shooter.updateVoltageCompensation();

        ArgumentCaptor<PIDFCoefficients> captor =
                ArgumentCaptor.forClass(PIDFCoefficients.class);

        verify(leftMotor, times(2)).setPIDFCoefficients(
                eq(DcMotor.RunMode.RUN_USING_ENCODER),
                captor.capture()
        );

        PIDFCoefficients updatedCoefficients =
                captor.getValue();

        // F = 12 * 12 / 10 = 14.4
        assertEquals(14.4, updatedCoefficients.f, 0.001);
    }
}
