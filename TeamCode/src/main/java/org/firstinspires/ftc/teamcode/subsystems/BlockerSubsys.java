package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.globals.RobotConstants;

public class BlockerSubsys {
    private final Servo servo;
    private boolean open = false;

    public BlockerSubsys(HardwareMap hwMap) {
        servo = hwMap.get(Servo.class, RobotConstants.blockerName);
    }

    public void open() { open = true; servo.setPosition(RobotConstants.blockerOpen); }

    public boolean isOpen() { return open; }

    public void close() { open = false; servo.setPosition(RobotConstants.blockerClosed); }
}
