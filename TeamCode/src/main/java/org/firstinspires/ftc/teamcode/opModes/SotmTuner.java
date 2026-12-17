package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.globals.Robot;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotConstants.Alliance;

// Shooting on the move tuning: flywheel and hood use the lookup tables, turret aims at the shifted point.
// Stick scale caps your speed so every pass is the same speed. LB toggles intake, hold B to rapid fire.
@Configurable
@TeleOp(name = "Sotm Tuner")
public class SotmTuner extends OpMode {
    public static double stickScale = 0.4;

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

    @Override
    public void start() {
        robot.turret.track();
    }

    @Override
    public void loop() {
        robot.driveFieldCentric(-gamepad1.left_stick_y * stickScale, -gamepad1.left_stick_x * stickScale, -gamepad1.right_stick_x * stickScale);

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
        Velocity v = robot.follower.velocity();
        tele.addData("Speed in/s", v.linSpeed());
        tele.addData("Vx", v.vx);
        tele.addData("Vy", v.vy);
        tele.addData("Lead time", robot.getLeadTime());
        tele.addData("Real distance", robot.getDistance());
        tele.addData("Aim distance", robot.getAimDistance());
        tele.addData("Aim shift x", robot.getAimPoint().x() - pose.x());
        tele.addData("Shooter target", robot.shooter.getTargetRpm());
        tele.addData("Shooter rpm", robot.shooter.getRpm());
        tele.addData("Turret target", robot.turret.getTargetDeg());
        tele.addData("Turret angle", robot.turret.getAngleDeg());
        tele.addData("Voltage", robot.getVoltage());
        tele.addData("X", pose.x());
        tele.addData("Y", pose.y());
        tele.addData("Heading", Math.toDegrees(pose.heading()));
        tele.update();
    }
}
