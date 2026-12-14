package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.globals.Robot;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotConstants.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// Same paths as FirstAuto. Turret homes during init, flywheel stays off until start, then runs off the lookup tables.
@Autonomous(name = "FirstAutoRoutine")
public class FirstAutoRoutine extends OpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 6, 180);
    private final Pose path1 = poseFactory.of(6.5, 10, 270);
    private final Pose path1Control1 = poseFactory.of(25, 6, 180); // keeps the start heading at 180
    private final Pose path1Control2 = poseFactory.of(6.5, 40, 270); // straight above the end, so it comes down onto the balls head on
    private final Pose pushEnd = poseFactory.of(6.5, 7, 270); // slow push into the balls, 4in past the end of path 1
    private final Pose shiftEnd = poseFactory.of(8.5, 7, 270); // small move in +x after the balls are in
    private final Pose point2Start = poseFactory.of(10, 6.5, 180);
    private final Pose point2 = poseFactory.of(47, 121, 90);
    private final Pose point2Control1 = poseFactory.of(19, 71, 0);
    private final Pose point3Start = poseFactory.of(47, 120, 90);
    private final Pose point3 = poseFactory.of(47, 127.5, 90);
    private final Pose scuffed = poseFactory.of(47, 122, 90);
    private final Pose point4Start = poseFactory.of(47, 120, 90);
    private final Pose point4 = poseFactory.of(22, 70, 180);
    private final Pose point4Control1 = poseFactory.of(22, 70, 180);


    private static final double path1Speed = 0.5; // fraction of full speed for the path 1 spline and the +x shift
    private static final double pushSpeed = 0.15; // fraction of full speed for the push into the balls
    private static final double pushTimeoutMs = 1500, pushHoldMs = 1000; // stop waiting if the balls/wall block the push, then sit for 1s
    private static final double path2SettleMs = 1000; // wait at the end of path 2 before the 2nd shot
    private static final double flowerSettleMs = 800; // wait after the flower paths before the 3rd shot

    private Robot robot;
    private Follower follower;

    // Splines around the balls at the edge and arrives facing 270 so the intake hits them head on.
    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1).tangent();
    }

    public Path push() {
        return Paths.line(path1, pushEnd).constant(path1);
    }

    public Path shift() {
        return Paths.line(pushEnd, shiftEnd).constant(pushEnd);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path flowerStuff() {
        return Paths.line(point3, scuffed).reverseTangent();
    }

    public Path flowerStuffCont() {
        return Paths.line(scuffed, point3).linear(scuffed, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    // Waits for the flywheel (gives up after shooterSpinUpMs), feeds for ms, then closes the blocker.
    private Command shoot(double ms) {
        return sequential(
                race(waitUntil(robot.shooter::atSpeed), waitMs(RobotConstants.shooterSpinUpMs)),
                instant(robot::shoot),
                waitMs(ms),
                instant(robot::stopShooting));
    }

    // Fraction of full path speed, NONE = no limit (the default). Shared config, so always set it back.
    private void setPathSpeed(double speed) {
        Constants.foresightConfig.maxPathSpeed.set(speed);
    }

    // Runs the action once the current path passes t (0 to 1).
    private Command atT(double t, Runnable action) {
        return sequential(waitUntil(() -> follower.parametricCompletion() >= t), instant(action));
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> robot.shooter.setOn(true)),
                shoot(500),

                instant(robot::startIntake),
                instant(() -> setPathSpeed(path1Speed)),
                follow(follower, path1()),
                instant(() -> setPathSpeed(pushSpeed)),
                race(follow(follower, push()), waitMs(pushTimeoutMs)),
                waitMs(pushHoldMs),
                instant(() -> setPathSpeed(path1Speed)),
                follow(follower, shift()),
                instant(() -> setPathSpeed(ForesightConfig.Constraint.NONE)),

                instant(robot::stopIntake),
                parallel(follow(follower, path2()), atT(0.65, robot.flower::deploy)),
                waitMs(path2SettleMs),
                shoot(500),

                instant(robot::startIntake),
                follow(follower, path3()),
                follow(follower, flowerStuff()),
                follow(follower, flowerStuffCont()),
                waitMs(flowerSettleMs),
                shoot(700),
                instant(robot::stopIntake),

                parallel(follow(follower, path4()), atT(0.6, robot.flower::retract)),
                hold(follower, point4),
                instant(() -> robot.shooter.setOn(false))
        );
    }

    @Override
    public void init() {
        setPathSpeed(ForesightConfig.Constraint.NONE);
        RobotConstants.alliance = Alliance.RED;
        robot = new Robot(hardwareMap);
        follower = robot.follower;
        follower.setPose(start);
        robot.shooter.setOn(false);
        robot.flower.retract();
        robot.blocker.close();
    }

    // Runs the turret homing (and spin) before the match starts, flywheel stays off.
    @Override
    public void init_loop() {
        robot.update();
        telemetry.addData("Turret homed", robot.turret.isHomed());
        telemetry.update();
    }

    @Override
    public void start() {
        robot.turret.track();
        schedule(autoRoutine());
    }

    @Override
    public void stop() {
        setPathSpeed(ForesightConfig.Constraint.NONE);
    }

    // Robot.update also saves the pose every loop, so teleop gets the final position.
    @Override
    public void loop() {
        robot.update();

        Pose pose = follower.pose();
        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading", Math.toDegrees(pose.heading()));
        telemetry.addData("Path t", follower.parametricCompletion());
        telemetry.addData("Follower mode", follower.mode());
        telemetry.addData("Shooter rpm", robot.shooter.getRpm());
        telemetry.addData("Shooter target", robot.shooter.getTargetRpm());
        telemetry.addData("Distance", robot.getDistance());
        telemetry.update();
    }
}
