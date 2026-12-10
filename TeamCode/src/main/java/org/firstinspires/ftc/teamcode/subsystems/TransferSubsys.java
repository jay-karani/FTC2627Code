package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.globals.RobotConstants;

public class TransferSubsys {
    private final DcMotorEx motor;
    private double lastVelocity = Double.NaN;

    // Same built-in velocity PIDF setup as the intake.
    public TransferSubsys(HardwareMap hwMap, double voltage) {
        motor = hwMap.get(DcMotorEx.class, RobotConstants.transferName);
        motor.setDirection(RobotConstants.transferDirection);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double f = 32767.0 / RobotConstants.feedMaxTicksPerSec * RobotConstants.nominalVoltage / voltage;
        motor.setVelocityPIDFCoefficients(0.1 * f, 0.01 * f, 0, f);
    }

    // Same direction as the intake, balls sit still.
    public void idle() { setVelocity(RobotConstants.feedVelocity); }

    // Opposite direction to the intake, balls get kicked up to the shooter.
    public void feed() { setVelocity(-RobotConstants.feedVelocity); }

    public void stop() { setVelocity(0); }

    private void setVelocity(double velocity) {
        if (velocity == lastVelocity) return;
        lastVelocity = velocity;
        motor.setVelocity(velocity);
    }
}
