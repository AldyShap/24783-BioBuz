package org.firstinspires.ftc.teamcode.pedro.OpModes.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.pedro.subsystems.Turret;

@TeleOp(name = "BioBuzz_Optimal")
public class BioBuzzTeleOp extends LinearOpMode {

    // Ходовая
    private IMU imu;
    private Turret turret;
    private Stopper stopper;
//    private Stopper stopper;


    // Интеграция Voltage Compensation
    private VoltageSensor batteryVoltage;

    private static final double NOMINAL_VOLTAGE = 12.0;

    private double compensatedF;

    private double lastAppliedF = Double.NaN;
    // Механизмы

    private GoBildaPinpointDriver pinpointDriver;

    // Шутер на DcMotorEx для ПИД-контроля
    private DcMotorEx shooterLeft, shooterRight;

    // DriveTrain
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake;
    private double position = 1.0;

    // Настройки шутера
    // Настройки мотора REV HD Hex
    private static final double MOTOR_TICKS_PER_REV = 28.0;

    // Укажите передаточное число вашего UltraPlanetary (например, 3.0 для 3:1 или 1.0 если без картриджей)
    private static final double GEAR_RATIO = 1.0;

    // Результирующее кол-во тиков на оборот ВЫХОДНОГО вала
    private static final double TICKS_PER_REV = MOTOR_TICKS_PER_REV * GEAR_RATIO;

    // Желаемые обороты ВЫХОДНОГО ВАЛА (для 3:1 разумно ставить 1500-1800 RPM)
    private double targetRPM = 3000.0;
    private boolean isShooting = false;
    private boolean previousXState = false;

    private double P = 7;
    private double F = 10;

    @Override
    public void runOpMode() {

        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        // 1. Инициализация ходовой
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);


        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//        follower = Constants.create(hardwareMap);
//        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
//        pinpointDriver.resetPosAndIMU();

//         3. Интейк и Серво
        intake = hardwareMap.get(DcMotor.class, "intake");

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        // 4. Шутер (DcMotorEx + FLOAT)
        shooterLeft = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        shooterRight = hardwareMap.get(DcMotorEx.class, "shooterRight");

        shooterLeft.setDirection(DcMotor.Direction.FORWARD);
        shooterRight.setDirection(DcMotor.Direction.FORWARD);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Защита редукторов шутера
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        PIDFCoefficients new_pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        shooterLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new_pidfCoefficients);
        shooterRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new_pidfCoefficients);

        turret = new Turret(hardwareMap);
        stopper = new Stopper(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {

            double rotation = gamepad2.left_stick_x;

            Drive(
            -gamepad1.left_stick_y,
            gamepad1.left_stick_x,
            gamepad1.right_stick_x
        );

            turret.rotateTurret(rotation);

            updateVoltageCompensation();

            // --- Единая логика интейка без конфликтов ---
            if (gamepad2.b) {
                intake.setPower(1.0);
                stopper.set_stopper_position();
            } else if (gamepad2.a) {
                intake.setPower(-1.0);
                stopper.set_stopper_position();
            } else if (gamepad2.dpad_right) {
                intake.setPower(1.0);
                stopper.set_feed_position();
            } else if(gamepad2.dpad_left) {
                intake.setPower(-1.0);
                stopper.set_stopper_position();
            } else {
                intake.setPower(0.0);
//                stopper.set_stopper_position();
            }

//             --- ПИД-управление шутером (Кнопка X) ---
            boolean currentXState = gamepad2.x;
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

            double voltage = batteryVoltage.getVoltage();

//            // Телеметрия
            telemetry.addData("Shooter", isShooting ? "ON (%.0f RPM)": "OFF", targetRPM);
            telemetry.addData("Real RPM Left", "%.1f", (shooterLeft.getVelocity() * 60.0) / TICKS_PER_REV);
            telemetry.addData("Real RPM Right", "%.1f", (shooterRight.getVelocity() * 60.0) / TICKS_PER_REV);
            telemetry.addData("Turret Angle", turret.getTurretAngle());
            telemetry.addData("Turret Encoder", turret.turret.getCurrentPosition());
            telemetry.addData("position", stopper.get_position());
            telemetry.addData("Pose", position);

            telemetry.addData("Battery", voltage);
            telemetry.addData("Base F", F);
            telemetry.addData("Compensated F", compensatedF);
            telemetry.update();
        }
    }
    private void Drive(double y, double x, double rx) {
        double drive = y; // Forward
        double strafe = x * 1.1; // Strafe (with slip compensation)
        double rotate = rx*0.7; // Rotate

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