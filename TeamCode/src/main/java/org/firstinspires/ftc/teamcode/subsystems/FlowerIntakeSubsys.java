package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.globals.RobotConstants;

public class FlowerIntakeSubsys {
    private final Servo servo;
    private boolean deployed = false;

    public FlowerIntakeSubsys(HardwareMap hwMap) {
        servo = hwMap.get(Servo.class, RobotConstants.flowerName);
    }

    public void deploy() {
        deployed = true;
        servo.setPosition(RobotConstants.flowerOpen);
    }

    public void retract() {
        deployed = false;
        servo.setPosition(RobotConstants.flowerClosed);
    }

    public void toggle() {
        if (deployed) retract();
        else deploy();
    }
}
