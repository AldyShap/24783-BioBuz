package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.OpModes.Controllers.VelocityController;

public class ShooterPIDSV {

    // =========================
    // HARDWARE
    // =========================

    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;

    private VoltageSensor batteryVoltage;

    // =========================
    // MOTOR CONFIGURATION
    // =========================

    private static final double MOTOR_TICKS_PER_REV = 28.0;
    private static final double GEAR_RATIO = 1.0;

    private static final double TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * GEAR_RATIO;

    // =========================
    // VOLTAGE COMPENSATION
    // =========================

    private static final double NOMINAL_VOLTAGE = 12.0;

    // =========================
    // VELOCITY CONTROLLER
    // =========================

    private VelocityController velocityController;

    private double targetRPM = 3000.0;

    private double currentRPM = 0.0;
    private double currentPower = 0.0;

    // =========================
    // READINESS
    // =========================

    private static final double RPM_TOLERANCE = 100.0;

    // =========================
    // CONSTRUCTOR
    // =========================

    public ShooterPIDSV(HardwareMap hardwareMap) {

        this(
        hardwareMap.get(DcMotorEx.class, "shooterLeft"),
        hardwareMap.get(DcMotorEx.class, "shooterRight"),
        hardwareMap.voltageSensor.iterator().next()
        );
    }

    public ShooterPIDSV(
            DcMotorEx shooterLeft,
            DcMotorEx shooterRight,
            VoltageSensor batteryVoltage
    ) {
        this.shooterLeft = shooterLeft;
        this.shooterRight = shooterRight;
        this.batteryVoltage = batteryVoltage;

        shooterLeft.setDirection(DcMotor.Direction.FORWARD);
        shooterRight.setDirection(DcMotor.Direction.REVERSE);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        velocityController = new VelocityController(
                0.0005,
                0.05,
                0.0002,
                0.00025,
                2500.0,
                3500.0
        );
    }

    // =========================
    // SET TARGET RPM
    // =========================

    public void setRPM(double rpm) {
        targetRPM = rpm;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    // =========================
    // GET CURRENT RPM
    // =========================

    public double getRPM() {

        double ticksPerSecond = shooterLeft.getVelocity();

        currentRPM = ticksPerSecond * 60.0 / TICKS_PER_REV;

        return currentRPM;
    }

    // =========================
    // VOLTAGE COMPENSATION
    // =========================

    private double compensateVoltage(double power) {

        double voltage = batteryVoltage.getVoltage();

        if (voltage < 1.0 || !Double.isFinite(voltage)) {
            return power;
        }

        return power * NOMINAL_VOLTAGE / voltage;
    }

    // =========================
    // UPDATE SHOOTER
    // =========================

    public void update() {
        currentRPM = getRPM();

        if (targetRPM <= 0.0) {
            currentPower = 0.0;
            shooterLeft.setPower(0.0);
            shooterRight.setPower(0.0);
            return;
        }

        double power = velocityController.calculate(
                currentRPM,
                targetRPM
        );

        power = compensateVoltage(power);

        power = Math.max(-1.0, Math.min(1.0, power));

        currentPower = power;

        shooterLeft.setPower(power);
        shooterRight.setPower(power);
    }

    // =========================
    // SHOOTER READY
    // =========================

    public boolean isReady() {

        return Math.abs(currentRPM - targetRPM) < RPM_TOLERANCE;
    }

    // =========================
    // STOP SHOOTER
    // =========================

    public void stop() {

        targetRPM = 0.0;
        currentPower = 0.0;

        shooterLeft.setPower(0.0);
        shooterRight.setPower(0.0);
    }

    // =========================
    // TELEMETRY
    // =========================

    public double getCurrentPower() {
        return currentPower;
    }

    public double getBatteryVoltage() {
        return batteryVoltage.getVoltage();
    }
}