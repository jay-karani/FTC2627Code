package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.*;

import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;

// Angles are robot-relative, 0 = robot front, counter-clockwise positive (same as pedro heading).
public class TurretSubsys {
    private final CachedMotor motor;
    private final TouchSensor homeSwitch;
    private final Controller pdf = Controller.sum(
            Controller.proportional(() -> turretP),
            Controller.derivative(() -> turretD),
            Controller.staticFeedforward(() -> turretF));

    private boolean enabled = true, homed = false, spinning = false, tracking = false;
    private double offset = 0, angle = 0, target = 0, spinStart = 0, aimOffset = 0;

    public TurretSubsys(HardwareMap hwMap) {
        DcMotorEx raw = hwMap.get(DcMotorEx.class, turretName);
        raw.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        raw.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        raw.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor = new CachedMotor(raw, 0.005);
        motor.setDirection(turretDirection);
        homeSwitch = hwMap.get(TouchSensor.class, turretSwitchName);
    }

    public void toAngle(double degrees) {
        tracking = false;
        target = Math.toRadians(degrees);
    }

    public void track() { tracking = true; }

    // Driver trim added to the tracking angle, counter-clockwise positive.
    public void adjustAim(double degrees) { aimOffset += Math.toRadians(degrees); }

    public double getAimOffsetDeg() { return Math.toDegrees(aimOffset); }

    public void rehome() { homed = false; }

    // Turret stays off, update() does nothing.
    public void disable() {
        enabled = false;
        motor.setPower(0);
    }

    public boolean isHomed() { return homed && !spinning; }

    public double getAngleDeg() { return Math.toDegrees(angle); }

    public double getTargetDeg() { return Math.toDegrees(target); }

    // Call every loop. Homes first, spins one full turn back to home, then runs PDF (F = static friction), voltage compensated.
    public void update(Pose turretPose, double robotHeading, Pose goal, double voltage) {
        if (!enabled) return;
        double rawAngle = motor.raw().getCurrentPosition() * 2 * Math.PI / turretTicksPerRev;

        if (!homed) {
            if (homeSwitch.isPressed()) {
                offset = Math.toRadians(turretHomeAngleDeg) - rawAngle;
                homed = true;
                spinning = true;
                spinStart = rawAngle;
                target = 0;
            } else {
                motor.setPower(turretHomePower);
                return;
            }
        }

        if (spinning) {
            if (Math.abs(rawAngle - spinStart) < 2 * Math.PI) {
                motor.setPower(-turretSpinPower);
                return;
            }
            spinning = false;
            pdf.reset();
        }

        angle = rawAngle + offset;
        if (tracking) target = Math.atan2(goal.y() - turretPose.y(), goal.x() - turretPose.x()) - robotHeading + aimOffset;

        // Slip ring, so always take the shortest way around.
        double error = Angle.normalizeSigned(target - angle);
        double power = Math.abs(error) > Math.toRadians(turretToleranceDeg) ? pdf.calculate(target, error) : 0;
        motor.setPower(power * nominalVoltage / voltage);
    }
}
