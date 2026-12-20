package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    private DcMotor stopper;

    public Transfer(HardwareMap hardwareMap) {
        this.stopper = hardwareMap.get(DcMotor.class, "stopper");

        this.stopper.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public Transfer(DcMotor stopper) {
        this.stopper = stopper;
    }

    public void spinOn() {
        stopper.setPower(1.0);
    }


    public void spinOff() {
        stopper.setPower(0.0);
    }

    public void spin_reverse() {
        stopper.setPower(-1.0);
    }
}
