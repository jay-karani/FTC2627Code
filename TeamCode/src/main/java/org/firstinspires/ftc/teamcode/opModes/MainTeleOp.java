package org.firstinspires.ftc.teamcode.opModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.globals.Robot;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotConstants.Alliance;

@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends OpMode {
    private Robot robot;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        robot.follower.setPose(Robot.savedPose);
        robot.flower.retract();
        robot.blocker.close();
    }

    // X = blue, B = red
    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) RobotConstants.alliance = Alliance.BLUE;
        if (gamepad1.bWasPressed()) RobotConstants.alliance = Alliance.RED;
    }

    @Override
    public void start() {
        robot.turret.track();
    }

    @Override
    public void loop() {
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
