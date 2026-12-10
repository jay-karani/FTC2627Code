package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.globals.RobotConstants;

public class BlockerSubsys {
    private final Servo servo;

    public BlockerSubsys(HardwareMap hwMap) {
        servo = hwMap.get(Servo.class, RobotConstants.blockerName);
    }

    public void open() { servo.setPosition(RobotConstants.blockerOpen); }

    public void close() { servo.setPosition(RobotConstants.blockerClosed); }
}
