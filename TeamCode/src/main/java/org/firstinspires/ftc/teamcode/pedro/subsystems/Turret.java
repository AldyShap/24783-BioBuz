package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Turret {
    private static final double TICKS_PER_MOTOR_REV = 145.1;
    private static final double GEAR_RATIO = 6.0;

    private static final double MIN_TICKS = -326.5;
    private static final double MAX_TICKS = 326.5;


    public DcMotor turret;
    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap.get(DcMotor.class, "turret"));

        this.turret.setDirection(DcMotorSimple.Direction.REVERSE);
        this.turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        this.turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        this.turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        this.turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

    }

    public Turret(DcMotor turret) {
        this.turret = turret;
    }

    public void rotateTurret(double power) {

        int position = turret.getCurrentPosition();

        if (position <= MIN_TICKS && power < 0) {
            power = 0;
        }

        if (position >= MAX_TICKS && power > 0) {
            power = 0;
        }

        turret.setPower(power);
    }

    public double getTurretAngle() {

        return turret.getCurrentPosition() * 360.0
                / (TICKS_PER_MOTOR_REV * GEAR_RATIO);
    }
}
