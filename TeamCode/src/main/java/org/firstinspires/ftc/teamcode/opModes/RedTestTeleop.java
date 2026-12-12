package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.globals.Robot;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotConstants.Alliance;

// Start in the bottom left corner facing 90 deg. Field centric, turret tracks the closest red goal, shooter uses the lookup tables.
// RB shoot (hold), RT intake, LT outtake, triangle retract flower, cross deploy flower.
@TeleOp(name = "RedTestTeleop")
public class RedTestTeleop extends OpMode {
    private enum Mode { IDLE, INTAKE, OUTTAKE, SHOOT }

    private final Pose startPose = new Pose(6, 7, Math.toRadians(90));
    private Robot robot;
    private Telemetry tele;
    private Mode mode = null;

    @Override
    public void init() {
        tele = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        RobotConstants.alliance = Alliance.RED;
        robot = new Robot(hardwareMap);
        robot.follower.setPose(startPose);
        robot.flower.retract();
        robot.blocker.close();
    }

    // Turret homes on the first loops, then tracks.
    @Override
    public void start() {
        robot.turret.track();
    }

    @Override
    public void loop() {
        robot.driveFieldCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, -gamepad1.right_stick_x);

        if (gamepad1.triangleWasPressed()) robot.flower.retract();
        if (gamepad1.crossWasPressed()) robot.flower.deploy();

        Mode next = Mode.IDLE;
        if (gamepad1.right_bumper) next = Mode.SHOOT;
        else if (gamepad1.left_trigger > 0.1) next = Mode.OUTTAKE;
        else if (gamepad1.right_trigger > 0.1) next = Mode.INTAKE;

        // Only write to the hardware when the mode changes.
        if (next != mode) {
            mode = next;
            switch (mode) {
                case SHOOT:
                    robot.shoot();
                    break;
                case INTAKE:
                    robot.startIntake();
                    break;
                case OUTTAKE:
                    robot.blocker.close();
                    robot.intake.out();
                    robot.transfer.stop();
                    break;
                default:
                    robot.blocker.close();
                    robot.stopIntake();
            }
        }

        robot.update();

        Pose pose = robot.follower.pose();
        tele.addData("Mode", mode);
        tele.addData("Distance", robot.getDistance());
        tele.addData("Shooter target", robot.shooter.getTargetRpm());
        tele.addData("Shooter rpm", robot.shooter.getRpm());
        tele.addData("Hood", robot.shooter.getHood());
        tele.addData("Turret homed", robot.turret.isHomed());
        tele.addData("X", pose.x());
        tele.addData("Y", pose.y());
        tele.addData("Heading", Math.toDegrees(pose.heading()));
        tele.update();
    }
}
