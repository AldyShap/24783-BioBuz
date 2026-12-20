package org.firstinspires.ftc.teamcode.pedro.OpModes.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name="Shooter PIDF Tuning")
public class ShooterTuning extends OpMode {

    // Интеграция Voltage Compensation
    private VoltageSensor batteryVoltage;

    private static final double NOMINAL_VOLTAGE = 12.0;

    private double compensatedF;

    private boolean lowSpeedMode = false;
    private double lastAppliedF = Double.NaN;
    public DcMotorEx shooterLeft, shooterRight;
    public DcMotor intake;
    private static final double MOTOR_TICKS_PER_REV = 28.0;

    // Укажите передаточное число вашего UltraPlanetary (например, 3.0 для 3:1 или 1.0 если без картриджей)
    private static final double GEAR_RATIO = 1.0;

    // Результирующее кол-во тиков на оборот ВЫХОДНОГО вала
    private static final double TICKS_PER_REV = MOTOR_TICKS_PER_REV * GEAR_RATIO;

    // Желаемые обороты ВЫХОДНОГО ВАЛА (для 3:1 разумно ставить 1500-1800 RPM)
    private double targetRPM = 3000.0;
    private double targetVel = 1400;

    double targetTicksPerSec = (targetRPM * TICKS_PER_REV) / 60.0;
    public double lowVelocity = 500;

    public double curTargetVelocity = targetTicksPerSec;

    double P = 8; // 12
    double F = 12; // 14

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};

    int stepIndex = 1;
    @Override
    public void init() {
        // Voltage
        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        // Hardware
        shooterLeft = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        shooterRight = hardwareMap.get(DcMotorEx.class, "shooterRight");

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterRight.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);

        // Даю одинаковые PIDF для двух моторов. Стоит тюнить их отдельно.
        shooterLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooterRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        telemetry.addData("Initialization", "Complete");

    }

    @Override
    public void loop() {

        if (gamepad1.yWasPressed()) {
            lowSpeedMode = !lowSpeedMode;
        }

        targetTicksPerSec = targetRPM * TICKS_PER_REV / 60.0;

        curTargetVelocity = lowSpeedMode
                ? lowVelocity
                : targetTicksPerSec;

        if(gamepad2.dpadUpWasPressed()) {
            targetRPM += stepSizes[stepIndex];
            targetTicksPerSec = targetRPM * TICKS_PER_REV / 60.0;
        }
        if(gamepad2.dpadDownWasPressed()) {
            targetRPM -= stepSizes[stepIndex];
            targetTicksPerSec = targetRPM * TICKS_PER_REV / 60.0;
        }


        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
            lastAppliedF = Double.NaN;
        }

        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
            lastAppliedF = Double.NaN;
        }

        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
            lastAppliedF = Double.NaN;
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
            lastAppliedF = Double.NaN;
        }

        if (gamepad1.b) {
            intake.setPower(1.0);
        } else if (gamepad1.a) {
            intake.setPower(-1.0);
        } else {
            intake.setPower(0.0);
        }

        updateVoltageCompensation();

        shooterLeft.setVelocity(curTargetVelocity);
        shooterRight.setVelocity(curTargetVelocity);

        double curCelocity1 = shooterLeft.getVelocity();
        double curCelocity2 = shooterRight.getVelocity();

        double error1 = curTargetVelocity - curCelocity1;
        double error2 = curTargetVelocity - curCelocity2;

        double voltage = batteryVoltage.getVoltage();

        double rpmLeft = shooterLeft.getVelocity()
                * 60.0 / TICKS_PER_REV;

        double rpmRight = shooterRight.getVelocity()
                * 60.0 / TICKS_PER_REV;

        telemetry.addData("Battery", voltage);
        telemetry.addData("Base F", F);
        telemetry.addData("Compensated F", compensatedF);

        telemetry.addData("Target RPM", targetRPM);
        telemetry.addData("Left RPM", rpmLeft);
        telemetry.addData("Right RPM", rpmRight);

        telemetry.addData("Left Error", targetRPM - rpmLeft);
        telemetry.addData("Right Error", targetRPM - rpmRight);

        telemetry.addData("Left Error Velocity", error1);
        telemetry.addData("Right Error Velocity", error2);

        telemetry.addData("Step", stepSizes[stepIndex]);
        telemetry.update();
    }

    private void updateVoltageCompensation() {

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
