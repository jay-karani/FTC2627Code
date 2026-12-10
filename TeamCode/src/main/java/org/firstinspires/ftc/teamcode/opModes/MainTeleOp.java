package org.firstinspires.ftc.teamcode.opModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.globals.Robot;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotConstants.Alliance;

@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        robot.follower.setPose(Robot.savedPose);
        robot.flower.retract();
        robot.blocker.close();

        // X = blue, B = red
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) RobotConstants.alliance = Alliance.BLUE;
            if (gamepad1.bWasPressed()) RobotConstants.alliance = Alliance.RED;
        }

        robot.turret.track();

        while (opModeIsActive()) {
            robot.follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

            if (gamepad1.aWasPressed()) robot.startIntake();
            if (gamepad1.bWasPressed()) robot.stopIntake();
            if (gamepad1.yWasPressed()) robot.intake.out();
            if (gamepad1.leftBumperWasPressed()) robot.flower.toggle();
            if (gamepad1.rightBumperWasPressed()) robot.shoot();
            if (gamepad1.rightBumperWasReleased()) robot.stopShooting();
            if (gamepad1.xWasPressed()) robot.turret.track();
            if (gamepad1.dpadLeftWasPressed()) robot.turret.toAngle(0);
            if (gamepad1.backWasPressed()) robot.turret.rehome();

            robot.update();
        }
    }
}
