package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "BioBuzz_Optimal_1Driver")
public class RobotControlOneDriver extends LinearOpMode {

    // Ходовая
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private IMU imu;

    private Follower follower;

    // Механизмы
    private DcMotor intake, stopper;

    private GoBildaPinpointDriver pinpointDriver;

    // Шутер на DcMotorEx для ПИД-контроля
    private DcMotorEx shooterLeft, shooterRight;

    // Настройки шутера
    // Настройки мотора REV HD Hex
    private static final double MOTOR_TICKS_PER_REV = 28.0;

    // Укажите передаточное число вашего UltraPlanetary (например, 3.0 для 3:1 или 1.0 если без картриджей)
    private static final double GEAR_RATIO = 1.0;

    // Результирующее кол-во тиков на оборот ВЫХОДНОГО вала
    private static final double TICKS_PER_REV = MOTOR_TICKS_PER_REV * GEAR_RATIO;

    // Желаемые обороты ВЫХОДНОГО ВАЛА (для 3:1 разумно ставить 1500-1800 RPM)
    private double targetRPM = 2600.0;
    private boolean isShooting = false;
    private boolean previousXState = false;

    double P = 18;
    double F = 13.5;

    @Override
    public void runOpMode() {

        // 1. DriveTrain initialization
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);


        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Follower and pinpoint
        follower = Constants.create(hardwareMap);

        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpointDriver.resetPosAndIMU();

        // 3. Intake and Stopper
        intake = hardwareMap.get(DcMotor.class, "intake");
        stopper = hardwareMap.get(DcMotor.class, "stopper");

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        stopper.setDirection(DcMotorSimple.Direction.REVERSE);

        // 4. Shooter (DcMotorEx + FLOAT)
        shooterLeft = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        shooterRight = hardwareMap.get(DcMotorEx.class, "shooterRight");

        shooterLeft.setDirection(DcMotor.Direction.REVERSE);
        shooterRight.setDirection(DcMotor.Direction.FORWARD);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Protection the reduction of the shooter
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // PIDF coefficients for the shooter
        PIDFCoefficients new_pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);

        shooterLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new_pidfCoefficients);
        shooterRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new_pidfCoefficients);


        waitForStart();

        while (opModeIsActive()) {
            double drive = -gamepad1.left_stick_y; // Forward
            double strafe = gamepad1.left_stick_x * 1.1; // Strafe (with slip compensation)
            double rotate = gamepad1.right_stick_x * 0.7; // Rotate (power limiting for leisure movement)

            // Inverse kinematics equations
            double frontLeftPower = drive + strafe + rotate;
            double backLeftPower = drive - strafe + rotate;
            double frontRightPower = drive - strafe - rotate;
            double backRightPower = drive + strafe - rotate;

            // Power normalization
            double max = Math.max(Math.abs(frontLeftPower),
                    Math.max(Math.abs(frontRightPower), Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));

            if (max > 1.0) {
                frontLeftPower /= max;
                frontRightPower /= max;
                backLeftPower /= max;
                backRightPower /= max;
            }

            // Setting power to drivetrain
            frontLeft.setPower(frontLeftPower);
            frontRight.setPower(frontRightPower);
            backLeft.setPower(backLeftPower);
            backRight.setPower(backRightPower);





            // --- Единая логика интейка без конфликтов ---
            if (gamepad1.b) {
                intake.setPower(1.0);
                stopper.setPower(0);
            } else if (gamepad1.a) {
                intake.setPower(-1.0);
                stopper.setPower(0.0);
            } else if (gamepad1.left_bumper) {
                intake.setPower(0.0);
                stopper.setPower(-1.0);
            } else if (gamepad1.dpad_right) {
                intake.setPower(1.0);
                stopper.setPower(1.0);
            } else if(gamepad1.dpad_left) {
                intake.setPower(-1);
                stopper.setPower(-1);
            }else {
                intake.setPower(0.0);
                stopper.setPower(0.0);
            }

//             --- ПИД-управление шутером (Кнопка X) ---
            boolean currentXState = gamepad1.x;
            if (currentXState && !previousXState) {
                isShooting = !isShooting;
            }
            previousXState = currentXState;

            double targetTicksPerSec = isShooting ? (targetRPM * TICKS_PER_REV) / 60.0 : 0.0;
//            double targetTicksPerSec = isShooting ? 0.55: 0;
            shooterLeft.setVelocity(targetTicksPerSec);
            shooterRight.setVelocity(targetTicksPerSec);
//            shooterLeft.setPower(targetTicksPerSec);
//            shooterRight.setPower(targetTicksPerSec);

            // Telemetry
            telemetry.addData("Shooter", isShooting ? "ON (%.0f RPM)": "OFF", targetRPM);
            telemetry.addData("Real RPM Left", "%.1f", (shooterLeft.getVelocity() * 60.0) / TICKS_PER_REV);
            telemetry.addData("Real RPM Right", "%.1f", (shooterRight.getVelocity() * 60.0) / TICKS_PER_REV);
            telemetry.update();
        }
    }
    private void Drive(double y, double x, double rx) {
        double drive = y; // Forward
        double strafe = x * 1.1; // Strafe (with slip compensation)
        double rotate = rx * 0.7; // Rotate

        // Inverse kinematics equations
        double frontLeftPower = drive + strafe + rotate;
        double backLeftPower = drive - strafe + rotate;
        double frontRightPower = drive - strafe - rotate;
        double backRightPower = drive + strafe - rotate;

        // Нормализация мощности
        double max = Math.max(Math.abs(frontLeftPower),
                Math.max(Math.abs(frontRightPower), Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }
}