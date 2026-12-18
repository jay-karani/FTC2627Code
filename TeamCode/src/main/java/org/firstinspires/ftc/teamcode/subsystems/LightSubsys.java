package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

// goBILDA Prism in PWM mode, the servo position (default 600-2400us range) selects the color or animation.
public class LightSubsys {
    private final Servo servo;
    private double lastPos = -1;

    public LightSubsys(HardwareMap hwMap) {
        servo = hwMap.get(Servo.class, lightName);
    }

    // Call every loop, only writes when the position changes. Homing first, then shooting (blocker open), otherwise normal.
    public void update(boolean homing, boolean shooting) {
        double pos = lightNormalPos;
        if (homing) pos = lightHomingPos;
        else if (shooting) pos = lightShootingPos;

        if (pos == lastPos) return;
        lastPos = pos;
        servo.setPosition(pos);
    }
}
