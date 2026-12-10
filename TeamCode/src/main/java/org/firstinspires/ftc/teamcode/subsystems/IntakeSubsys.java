package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.globals.RobotConstants;

public class IntakeSubsys {
    private final DcMotorEx motor;
    private double lastVelocity = Double.NaN;

    // Uses the hub's built-in velocity PIDF, F is scaled by battery voltage once at init (FTC PIDF guide: P = 0.1F, I = 0.1P).
    public IntakeSubsys(HardwareMap hwMap, double voltage) {
        motor = hwMap.get(DcMotorEx.class, RobotConstants.intakeName);
        motor.setDirection(RobotConstants.intakeDirection);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double f = 32767.0 / RobotConstants.feedMaxTicksPerSec * RobotConstants.nominalVoltage / voltage;
        motor.setVelocityPIDFCoefficients(0.1 * f, 0.01 * f, 0, f);
    }

    public void in() { setVelocity(RobotConstants.feedVelocity); }

    public void out() { setVelocity(-RobotConstants.feedVelocity); }

    public void stop() { setVelocity(0); }

    // Only sends a new velocity to the hub when it changes.
    private void setVelocity(double velocity) {
        if (velocity == lastVelocity) return;
        lastVelocity = velocity;
        motor.setVelocity(velocity);
    }
}
