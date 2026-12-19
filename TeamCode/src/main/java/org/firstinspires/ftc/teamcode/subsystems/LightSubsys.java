package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

// goBILDA Prism in PWM mode, the servo position selects a saved artboard.
public class LightSubsys {
    private final Servo servo;
    private double lastPos = -1;

    public LightSubsys(HardwareMap hwMap) {
        ServoImplEx prism = hwMap.get(ServoImplEx.class, lightName);
        prism.setPwmRange(new PwmControl.PwmRange(500, 2500)); // artboards sit below the default 600us
        servo = prism;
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
