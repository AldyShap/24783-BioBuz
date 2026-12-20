
package org.firstinspires.ftc.teamcode.pedro.OpModes.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "Shooter PIDSV Tuning")
public class ShooterPIDSVTuning extends OpMode {

    // Hardware
    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;
    private VoltageSensor batteryVoltage;

    // Motor configuration
    private static final double MOTOR_TICKS_PER_REV = 28.0;
    private static final double GEAR_RATIO = 1.0;
    private static final double TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * GEAR_RATIO;

    // Voltage
    private static final double NOMINAL_VOLTAGE = 12.0;

    // Manual power control
    private double testPower = 0.0;

    private final double[] powerSteps = {
            0.01, 0.02, 0.05, 0.10
    };

    private int stepIndex = 1;

    // Measurements
    private double leftRPM;
    private double rightRPM;

    private double leftVelocity;
    private double rightVelocity;

    private double voltage;

    @Override
    public void init() {

        shooterLeft = hardwareMap.get(
                DcMotorEx.class, "shooterLeft"
        );

        shooterRight = hardwareMap.get(
                DcMotorEx.class, "shooterRight"
        );

        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        shooterLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterRight.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addLine("Shooter PIDSV Calibration");
        telemetry.addLine("Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        // Select power increment
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % powerSteps.length;
        }

        // Increase / decrease power
        if (gamepad1.dpadUpWasPressed()) {
            testPower += powerSteps[stepIndex];
        }

        if (gamepad1.dpadDownWasPressed()) {
            testPower -= powerSteps[stepIndex];
        }

        // Clamp
        testPower = Math.max(0.0, Math.min(1.0, testPower));

        // Stop
        if (gamepad1.aWasPressed()) {
            testPower = 0.0;
        }

        // Apply same power to both motors
        shooterLeft.setPower(testPower);
        shooterRight.setPower(testPower);

        // Read velocity
        leftVelocity = shooterLeft.getVelocity();
        rightVelocity = shooterRight.getVelocity();

        // Convert ticks/sec to RPM
        leftRPM = leftVelocity * 60.0 / TICKS_PER_REV;
        rightRPM = rightVelocity * 60.0 / TICKS_PER_REV;

        voltage = batteryVoltage.getVoltage();

        // Voltage normalization reference
        double voltageFactor = voltage > 1.0
                ? NOMINAL_VOLTAGE / voltage
                : 1.0;

        // Approximate normalized power for recording
        double normalizedPower = testPower * voltageFactor;

        telemetry.addLine("=== CONTROLS ===");
        telemetry.addData("Dpad Up/Down", "Change power");
        telemetry.addData("B", "Change step");
        telemetry.addData("A", "Stop");

        telemetry.addLine("\n=== INPUT ===");
        telemetry.addData("Test Power", "%.3f", testPower);
        telemetry.addData("Step", "%.3f", powerSteps[stepIndex]);

        telemetry.addLine("\n=== MOTOR DATA ===");
        telemetry.addData("Left RPM", "%.1f", leftRPM);
        telemetry.addData("Right RPM", "%.1f", rightRPM);

        telemetry.addData("Left Ticks/sec", "%.1f", leftVelocity);
        telemetry.addData("Right Ticks/sec", "%.1f", rightVelocity);

        telemetry.addLine("\n=== VOLTAGE ===");
        telemetry.addData("Battery", "%.2f V", voltage);
        telemetry.addData("Voltage Factor", "%.3f", voltageFactor);
        telemetry.addData("Normalized Power", "%.3f", normalizedPower);

        telemetry.addLine("\n=== DIFFERENCE ===");
        telemetry.addData(
                "RPM Difference",
                "%.1f",
                Math.abs(leftRPM - rightRPM)
        );

        telemetry.update();
    }

    @Override
    public void stop() {
        shooterLeft.setPower(0.0);
        shooterRight.setPower(0.0);
    }
}
