package org.firstinspires.ftc.teamcode.pedro.subsystems;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.subsystems.Intake;

public class Shooter {
    private DcMotorEx shooterLeft, shooterRight;
    private static final double MOTOR_TICKS_PER_REV = 28.0;

    // Укажите передаточное число вашего UltraPlanetary (например, 3.0 для 3:1 или 1.0 если без картриджей)
    private static final double GEAR_RATIO = 1.0;

    // Результирующее кол-во тиков на оборот ВЫХОДНОГО вала
    private static final double TICKS_PER_REV = MOTOR_TICKS_PER_REV * GEAR_RATIO;

    // Желаемые обороты ВЫХОДНОГО ВАЛА (для 3:1 разумно ставить 1500-1800 RPM)
    private double targetRPM = 3000.0;
    private double targetVel = 1400;

    private double P = 8;
    private double F = 12; // 13.5

    double targetTicksPerSec = (targetRPM * TICKS_PER_REV) / 60.0;
    // Интеграция Voltage Compensation
    private VoltageSensor batteryVoltage;

    private static final double NOMINAL_VOLTAGE = 12.0;

    private double compensatedF;
    private double lastAppliedF = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        this(
                hardwareMap.get(DcMotorEx.class, "shooterLeft"),
                hardwareMap.get(DcMotorEx.class, "shooterRight"),
                hardwareMap.voltageSensor.iterator().next()
        );

        shooterLeft.setDirection(DcMotor.Direction.FORWARD);
        shooterRight.setDirection(DcMotor.Direction.FORWARD);
    }

    public Shooter(
            DcMotorEx shooterLeft,
            DcMotorEx shooterRight,
            VoltageSensor batteryVoltage
    ) {
        this.shooterLeft = shooterLeft;
        this.shooterRight = shooterRight;
        this.batteryVoltage = batteryVoltage;

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        PIDFCoefficients coefficients = new PIDFCoefficients(P, 0, 0, F);

        shooterLeft.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, coefficients
        );

        shooterRight.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, coefficients
        );
    }

    public void setRPM() {
        double targetTicksPerSec =
                (targetRPM * TICKS_PER_REV) / 60.0;

        shooterLeft.setVelocity(targetTicksPerSec);
        shooterRight.setVelocity(targetTicksPerSec);
    }

    public double getRPM() {
        return shooterLeft.getVelocity()
                * 60.0 / TICKS_PER_REV;
    }
    public boolean isReady() {
        return Math.abs(getRPM() - targetRPM) < 100;
    }

    public void stop() {
        shooterLeft.setVelocity(0);
        shooterRight.setVelocity(0);
    }

    public void updateVoltageCompensation() {

        double voltage = batteryVoltage.getVoltage();

        if (voltage < 1.0 || !Double.isFinite(voltage)) {
            return;
        }

        compensatedF = F * NOMINAL_VOLTAGE / voltage;

        if (Double.isNaN(lastAppliedF)
                || Math.abs(compensatedF - lastAppliedF) > 0.01) {

            PIDFCoefficients coefficients =
                    new PIDFCoefficients(P, 0, 0, compensatedF);

            shooterLeft.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, coefficients);

            shooterRight.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, coefficients);

            lastAppliedF = compensatedF;
        }
    }

}
