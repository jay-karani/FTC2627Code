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
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.globals.Robot;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotConstants.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "FirstAuto")
public class FirstAuto extends OpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 6, 180);
    private final Pose path1 = poseFactory.of(6.5, 10, 270);
    private final Pose path1Control1 = poseFactory.of(25, 6, 180);
    private final Pose path1Control2 = poseFactory.of(6.5, 40, 270);
    private final Pose path1backup = poseFactory.of(14, 13, 270);
    private final Pose pushEnd = poseFactory.of(6.5, 7, 270);
    private final Pose shiftEnd = poseFactory.of(8.5, 7, 270);
    private final Pose point2Start = poseFactory.of(path1backup.x(), path1backup.y(), 180);
    private final Pose point2 = poseFactory.of(47, 124, 90);
    private final Pose point2Control1 = poseFactory.of(19, 71, 0);
    private final Pose point3Start = poseFactory.of(49, 124.5, 90);
    private final Pose point3 = poseFactory.of(49, 127, 90);
    private final Pose point3Back = poseFactory.of(49, 121.5, 90);
    private final Pose point4Start = poseFactory.of(49, 121.5, 90);
    private final Pose point4Control1 = poseFactory.of(26, 97, 0);
    private final Pose point4 = poseFactory.of(26, 48, 180);
    private final Pose point5 = poseFactory.of(16.5, 48, 180);
    private final Pose point6 = poseFactory.of(47, 16, 180);
    private final Pose point7 = poseFactory.of(8.5, 68, 90);
    private final Pose point8 = poseFactory.of(8.5, 73, 90);
    private final Pose point9 = poseFactory.of(47, 16, 180);
    private final Pose point10 = poseFactory.of(9, 80, 270);
    private final Pose point11 = poseFactory.of(9, 90, 270);

    private static final double path1Speed = 0.8;
    private static final double pushSpeed = 0.15;
    private static final double pushTimeoutMs = 1000, pushHoldMs = 1000;
    private static final double path2SettleMs = 1250;
    private static final double flowerSettleMs = 1500;
    private static final double flowerRetractMs = 300;
    private static final double flower1StabilizeMs = 200; // pause after the first flower before shooting
    private static final double flower2SettleMs = 2200; // pause at the second flower
    private static final double flower2ShootWaitMs = 400; // pause before shooting after the second flower
    private static final double wallIntakeWaitMs = 600; // wait at the wall for the partner balls before running back
    private static final double startWaitMs = 250; // extra wait at the very start so the flywheel spins up before the first shot
    private static final double turnToleranceDeg = 3;
    private static final double turnTimeoutMs = 1000;
    private static final double path1HoldHeadingT = 0.3;

    private Robot robot;
    private Follower follower;

    public Path path1() {
        return Paths.curve(start, path1Control2, path1).heading(
                Interpolator.piecewise()
                        .until(path1HoldHeadingT, Interpolator.constant(start))
                        .until(1, Interpolator.linear(start, path1)));
    }

    public Path push() {
        return Paths.line(path1, pushEnd).constant(path1);
    }

    public Path shift() {
        return Paths.line(pushEnd, shiftEnd).constant(pushEnd);
    }

    public Path path1Back() {
        return Paths.line(shiftEnd, path1backup).constant(shiftEnd);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).tangent();
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path3Back() {
        return Paths.line(point3, point3Back).constant(point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path5Back() {
        return Paths.line(point5, point4).constant(point5);
    }

    public Path path6() {
        return Paths.line(point4, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).constant(point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8);
    }

    public Path path9() {
        return Paths.line(point8, point9).constant(point9);
    }

    public Path path10() {
        return Paths.line(point9, point10).constant(point10);
    }

    public Path path11() {
        return Paths.line(point10, point11).constant(point11);
    }

    private Command shoot(double ms) {
        return sequential(
                race(waitUntil(robot.shooter::atSpeed), waitMs(RobotConstants.shooterSpinUpMs)),
                instant(robot::shoot),
                waitMs(ms),
                instant(robot::stopShooting));
    }

    private Command spinAndShoot(double ms) {
        return sequential(
                instant(() -> robot.shooter.setOn(true)),
                shoot(ms),
                instant(() -> robot.shooter.setOn(false)));
    }

    private Command turnTo(Pose at, Pose target) {
        Pose turnPose = new Pose(at.x(), at.y(), target.heading());
        return race(
                hold(follower, turnPose),
                waitUntil(() -> headingError(target.heading()) < Math.toRadians(turnToleranceDeg)),
                waitMs(turnTimeoutMs));
    }

    private double headingError(double targetRad) {
        double e = targetRad - follower.pose().heading();
        return Math.abs(Math.atan2(Math.sin(e), Math.cos(e)));
    }

    private void setPathSpeed(double speed) {
        Constants.foresightConfig.maxPathSpeed.set(speed);
    }

    private Command atT(double t, Runnable action) {
        return sequential(waitUntil(() -> follower.parametricCompletion() >= t), instant(action));
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> robot.shooter.setOn(true)),
                waitMs(startWaitMs),
                shoot(1200),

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
                follow(follower, path1Back()),
                turnTo(path1backup, point2Start),
                parallel(follow(follower, path2()), atT(0.65, robot.flower::deploy)),
                waitMs(path2SettleMs),
                shoot(500),

                instant(robot::startIntake),
                follow(follower, path3()),
                waitMs(flowerSettleMs),
                instant(robot::stopIntake),
                follow(follower, path3Back()),
                instant(robot.flower::retract),
                waitMs(flowerRetractMs),
                waitMs(flower1StabilizeMs),
                shoot(700),

                instant(() -> robot.shooter.setOn(false)),
                turnTo(point3Back, point4),
                parallel(follow(follower, path4()), atT(0.8, robot.flower::deploy)),

                instant(robot::startIntake),
                follow(follower, path5()),
                waitMs(flower2SettleMs),
              //  waitMs(pushHoldMs),
                follow(follower, path5Back()),
                instant(robot.flower::retract),
                waitMs(flowerRetractMs),

                parallel(follow(follower, path6()), atT(0.7, () -> robot.shooter.setOn(true))),
                waitMs(flower2ShootWaitMs),
                spinAndShoot(700),

                turnTo(point6, point7),
                follow(follower, path7()),
                instant(robot::startIntake),
                follow(follower, path8()),
                waitMs(wallIntakeWaitMs),
                turnTo(point8, point9),
                parallel(follow(follower, path9()), atT(0.7, () -> robot.shooter.setOn(true))),
                //instant(robot::stopIntake),
                spinAndShoot(700),

                turnTo(point9, point10),
                follow(follower, path10()),
                follow(follower, path11()),
                hold(follower, point11)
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