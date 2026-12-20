package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Flower {
    Servo flower;
    public Flower(HardwareMap hardwareMap) {
        this.flower = hardwareMap.get(Servo.class, "flower");
    }

    public void getFlower() {
        flower.setPosition(1.0);
    }

    public void closeFlower() {
        flower.setPosition(0.0);
    }
}
