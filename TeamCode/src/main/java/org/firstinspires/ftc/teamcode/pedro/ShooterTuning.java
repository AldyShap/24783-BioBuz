package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name="ShootTune")
public class ShooterTuning extends OpMode {

    public DcMotorEx shooterLeft, shooterRight;
    public DcMotor intake, stopper;
    private static final double MOTOR_TICKS_PER_REV = 28.0;

    // Укажите передаточное число вашего UltraPlanetary (например, 3.0 для 3:1 или 1.0 если без картриджей)
    private static final double GEAR_RATIO = 1.0;

    // Результирующее кол-во тиков на оборот ВЫХОДНОГО вала
    private static final double TICKS_PER_REV = MOTOR_TICKS_PER_REV * GEAR_RATIO;

    // Желаемые обороты ВЫХОДНОГО ВАЛА (для 3:1 разумно ставить 1500-1800 RPM)
    private double targetRPM = 2600.0;
    private double targetVel = 1400;

    double targetTicksPerSec = (targetRPM * TICKS_PER_REV) / 60.0;
    public double lowVelocity = 500;

    public double curTargetVelocity = targetTicksPerSec;

    double P = 12; //12
    double F = 14; // 14

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};

    int stepIndex = 1;
    @Override
    public void init() {
        shooterLeft = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        shooterRight = hardwareMap.get(DcMotorEx.class, "shooterRight");

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterRight.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);

        shooterLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooterRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        intake = hardwareMap.get(DcMotor.class, "intake");
        stopper = hardwareMap.get(DcMotor.class, "stopper");

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        stopper.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Initialization", "Complete");

    }

    @Override
    public void loop() {

        if (gamepad1.yWasPressed()) {
            if (curTargetVelocity == targetTicksPerSec) {
                curTargetVelocity = lowVelocity;
            } else {
                curTargetVelocity = targetTicksPerSec;
            }
        }

        if(gamepad2.dpadUpWasPressed()) {
            targetRPM += stepSizes[stepIndex];
        }
        if(gamepad2.dpadDownWasPressed()) {
            targetRPM -= stepSizes[stepIndex];
        }


        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }

        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        if (gamepad2.b) {
            intake.setPower(1.0);
            stopper.setPower(1.0);
        } else if (gamepad2.a) {
            intake.setPower(-1.0);
            stopper.setPower(-1.0);
        } else {
            intake.setPower(0.0);
            stopper.setPower(0.0);
        }

        PIDFCoefficients new_pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        shooterLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new_pidfCoefficients);
        shooterRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new_pidfCoefficients);

        shooterLeft.setVelocity(curTargetVelocity);
        shooterRight.setVelocity(curTargetVelocity);

        double curCelocity1 = shooterLeft.getVelocity();
        double curCelocity2 = shooterRight.getVelocity();

        double error1 = curTargetVelocity - curCelocity1;
        double error2 = curTargetVelocity - curCelocity2;

        telemetry.addData("Target", curTargetVelocity);
        telemetry.addData("Velocity1", curCelocity1);
        telemetry.addData("Error1", error1);
        telemetry.addData("Step", stepSizes[stepIndex]);
        telemetry.addData("P", P);
        telemetry.addData("F", F);
        telemetry.addData("Target RPM", targetRPM);
        telemetry.update();
    }


}
