package org.firstinspires.ftc.teamcode.opModes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.globals.Robot;

// Same as RedTestTeleop, but starts from where the auto ended.
@TeleOp(name = "Red TeleOp")
public class RedTeleop extends RedTestTeleop {
    @Override
    protected Pose startPose() { return Robot.savedPose; }
}
