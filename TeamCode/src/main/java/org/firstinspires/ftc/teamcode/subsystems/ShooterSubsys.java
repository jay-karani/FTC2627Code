package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.*;

import com.pedropathing.controllers.Controller;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.util.InterpLUT;

public class ShooterSubsys {
    private final CachedMotor motor;
    private final Servo hood;
    private final InterpLUT rpmLUT = new InterpLUT(lutDistances, lutRpms);
    private final InterpLUT hoodLUT = new InterpLUT(lutDistances, lutHoods);
    // PVS: kS to overcome friction, kV * target rpm, kP * error.
    private final Controller pvs = Controller.sum(
            Controller.staticTargetFeedforward(() -> shooterS),
            Controller.proportionalFeedforward(() -> shooterV),
            Controller.proportional(() -> shooterP));

    private boolean manual = false, on = true;
    private double targetRpm = 0, rpm = 0, hoodPos = Double.NaN;

    public ShooterSubsys(HardwareMap hwMap) {
        DcMotorEx raw = hwMap.get(DcMotorEx.class, shooterName);
        raw.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        raw.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor = new CachedMotor(raw, 0.005);
        motor.setDirection(shooterDirection);
        hood = hwMap.get(Servo.class, hoodName);
    }

    // Manual rpm and hood, used for tuning the lookup tables.
    public void set(double rpm, double hoodPosition) {
        manual = true;
        targetRpm = rpm;
        setHood(hoodPosition);
    }

    // Default: rpm and hood follow the lookup tables using the distance to the goal.
    public void useLookupTable() { manual = false; }

    public void toggle() { on = !on; }

    public void setOn(boolean on) { this.on = on; }

    public boolean isOn() { return on; }

    public boolean atSpeed() { return on && targetRpm > 0 && Math.abs(targetRpm - rpm) < shooterToleranceRpm; }

    public double getRpm() { return rpm; }

    public double getTargetRpm() { return targetRpm; }

    public double getHood() { return hoodPos; }

    // Call every loop.
    public void update(double distance, double voltage) {
        rpm = shooterEncoderSign * motor.raw().getVelocity() * 60 / shooterTicksPerRev;

        if (!manual) {
            targetRpm = rpmLUT.get(distance);
            setHood(hoodLUT.get(distance));
        }

        if (!on || targetRpm <= 0) {
            motor.setPower(0);
            return;
        }
        motor.setPower(pvs.calculate(targetRpm, targetRpm - rpm) * nominalVoltage / voltage);
    }

    // Clamped to the hood limits, only writes when the position changes.
    private void setHood(double position) {
        position = Range.clip(position, hoodMin, hoodMax);
        if (Math.abs(position - hoodPos) < 0.001) return;
        hoodPos = position;
        hood.setPosition(position);
    }
}
