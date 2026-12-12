package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.globals.Robot;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotConstants.Alliance;

// LUT tuning: start in the bottom left corner facing 90 deg, turret tracks the closest red goal.
// Set testRpm/testHood from Panels, then copy good rpm/hood values for each distance into the lookup tables.
// Shooter always runs at testRpm. LB toggles intake, hold B to feed. Graph "Shooter rpm", "Shooter target" and "Voltage" in Panels.
@Configurable
@TeleOp(name = "Shooter Tuner")
public class ShooterTuner extends OpMode {
    public static double testRpm = 3000, testHood = 0.7;

    private final Pose startPose = new Pose(6, 7, Math.toRadians(90));
    private Robot robot;
    private Telemetry tele;
    private boolean intaking = false;

    @Override
    public void init() {
        tele = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        RobotConstants.alliance = Alliance.RED;
        robot = new Robot(hardwareMap);
        robot.follower.setPose(startPose);
        robot.blocker.close();
    }

    // Turret homes on the first loops, then tracks.
    @Override
    public void start() {
        robot.turret.track();
    }

    @Override
    public void loop() {
        robot.driveFieldCentric(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

        robot.shooter.set(testRpm, testHood);
        if (gamepad1.leftBumperWasPressed()) {
            intaking = !intaking;
            if (intaking) robot.startIntake();
            else robot.stopIntake();
        }
        if (gamepad1.bWasPressed()) robot.shoot();
        if (gamepad1.bWasReleased()) {
            robot.stopShooting();
            robot.stopIntake();
            intaking = false;
        }

        robot.update();

        Pose pose = robot.follower.pose();
        tele.addData("Distance", robot.getDistance());
        tele.addData("Hood", robot.shooter.getHood());
        tele.addData("Shooter target", robot.shooter.getTargetRpm());
        tele.addData("Shooter rpm", robot.shooter.getRpm());
        tele.addData("Voltage", robot.getVoltage());
        tele.addData("Turret homed", robot.turret.isHomed());
        tele.addData("X", pose.x());
        tele.addData("Y", pose.y());
        tele.addData("Heading", Math.toDegrees(pose.heading()));
        tele.update();
    }
}
