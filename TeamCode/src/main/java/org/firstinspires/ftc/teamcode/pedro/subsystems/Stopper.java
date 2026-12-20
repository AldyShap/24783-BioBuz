package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Stopper {
    public Servo stopper;
    public Stopper(HardwareMap hardwareMap) {
        this.stopper = hardwareMap.get(Servo.class, "stopper");
    }

    public void set_stopper_position() {
        stopper.setPosition(1.0); // right - 1.0
    }

    public void set_feed_position() {
        stopper.setPosition(0.55); // left - 0
    }

    public double get_position() {
        return stopper.getPosition();
    }
}
