package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.globals.Robot;

// Set testRpm/testHood/testTurretDeg from Panels, then copy good rpm/hood values for each distance into the lookup tables.
@Configurable
@TeleOp(name = "Shooter Tuner")
public class ShooterTuner extends LinearOpMode {
    public static double testRpm = 3000, testHood = 0.5, testTurretDeg = 0;

    @Override
    public void runOpMode() {
        Telemetry tele = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        Robot robot = new Robot(hardwareMap);
        robot.follower.setPose(Robot.savedPose);
        robot.blocker.close();
        boolean manual = false;

        waitForStart();
        robot.turret.track();

        while (opModeIsActive()) {
            robot.follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

            if (gamepad1.aWasPressed()) manual = true;
            if (gamepad1.yWasPressed()) {
                manual = false;
                robot.shooter.useLookupTable();
            }
            if (manual) robot.shooter.set(testRpm, testHood);
            if (gamepad1.xWasPressed()) robot.turret.track();
            if (gamepad1.dpadUpWasPressed()) robot.turret.toAngle(testTurretDeg);
            if (gamepad1.leftBumperWasPressed()) robot.startIntake();
            if (gamepad1.rightBumperWasPressed()) robot.shoot();
            if (gamepad1.rightBumperWasReleased()) robot.stopShooting();

            robot.update();

            tele.addData("A manual, Y lookup table", "");
            tele.addData("Distance", robot.getDistance());
            tele.addData("Shooter rpm", robot.shooter.getRpm());
            tele.addData("Shooter target", robot.shooter.getTargetRpm());
            tele.addData("Turret deg", robot.turret.getAngleDeg());
            tele.addData("Turret target", robot.turret.getTargetDeg());
            tele.addData("Turret homed", robot.turret.isHomed());
            tele.addData("Voltage", robot.getVoltage());
            tele.update();
        }
    }
}
