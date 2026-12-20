package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {

    private final DcMotor intake;
    private final Stopper stopper;

    // Реальный робот
    public Intake(HardwareMap hardwareMap) {
        this(
                hardwareMap.get(DcMotor.class, "intake"),
                new Stopper(hardwareMap)
        );

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    // Unit-тесты
    public Intake(DcMotor intake, Stopper stopper) {
        this.intake = intake;
        this.stopper = stopper;
    }

    public void spin() {
        intake.setPower(1.0);
        stopper.set_stopper_position();
    }

    public void spinReverse() {
        intake.setPower(-1.0);
        stopper.set_stopper_position();
    }

    public void stop() {
        intake.setPower(0.0);
        stopper.set_stopper_position();
    }

    public void feedOn() {
        intake.setPower(1.0);
        stopper.set_feed_position();
    }

    public void feedOff() {
        intake.setPower(0.0);
        stopper.set_stopper_position();
    }
}