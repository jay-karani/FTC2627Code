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

@Autonomous(name = "Red 3 Tip")
public class RedThreeTipAuto extends OpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(6.1, 12, 270);
    private final Pose gardenIntake = poseFactory.of(7.1, 10.25, 268);
    private final Pose gardenBack = poseFactory.of(10.1, 12.25, 270);
    private final Pose firstFlower = poseFactory.of(49, 121.5, 90);
    private final Pose firstFlowerIntake = poseFactory.of(49, 125.6, 90);
    private final Pose firstFlowerBack = poseFactory.of(49, 120.5, 90);
    private final Pose moveToPartner = poseFactory.of(24, 135, 180);
    private final Pose partnerIntake = poseFactory.of(9.5, 135, 180);
    private final Pose partnerBack = poseFactory.of(13, 131, 180);
    private final Pose shootPartner = poseFactory.of(42, 12, 105.452);
    private final Pose moveToSecondFlower = poseFactory.of(20, 47, 180);
    private final Pose intakeSecondFlower = poseFactory.of(14.75, 47, 180);
    private final Pose secondFlowerBack = poseFactory.of(23, 47, 180);
    private final Pose parkPath = poseFactory.of(14, 95, 90);

    private static final double settleMs = 500, shootMs = 500, intakeMs = 1500;
    private static final double preloadShootMs = 1200;
    private static final double gardenSpeed = 0.5, partnerSpeed = 0.2, sprintSpeed = 0.7, sprintEndSpeed = 0.45; // fraction of full speed

    private Robot robot;
    private Follower follower;

    public Path gardenIntake() {
        return Paths.line(startPose, gardenIntake).linear(startPose, gardenIntake)
                .with(Constants.foresightConfig.maxPathSpeed.at(gardenSpeed));
    }

    // Off the walls so there is room to turn.
    public Path gardenBack() {
        return Paths.line(gardenIntake, gardenBack).constant(gardenBack);
    }

    // Turn to tangent, drive past the hive, then straighten out with the flower.
    public Path firstFlower() {
        double tangent = direction(gardenBack, firstFlower);
        return Paths.line(gardenBack, firstFlower).heading(
                Interpolator.piecewise()
                        .until(0.25, Interpolator.linear(gardenBack.heading(), tangent))
                        .until(0.85, Interpolator.constant(tangent))
                        .until(0.95, Interpolator.linear(tangent, firstFlower.heading()))
                        .until(1, Interpolator.constant(firstFlower)))
                .with(Constants.foresightConfig.maxPathSpeed.at(sprintSpeed));
    }

    public Path firstFlowerIntake() {
        return Paths.line(firstFlower, firstFlowerIntake).constant(firstFlowerIntake);
    }

    public Path firstFlowerBack() {
        return Paths.line(firstFlowerIntake, firstFlowerBack).constant(firstFlowerBack);
    }

    // Done turning by halfway, before it gets close to the top wall.
    public Path moveToPartner() {
        return Paths.line(firstFlowerBack, moveToPartner).heading(
                Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(firstFlowerBack, moveToPartner))
                        .until(1, Interpolator.constant(moveToPartner)));
    }

    public Path partnerIntake() {
        return Paths.line(moveToPartner, partnerIntake).constant(partnerIntake)
                .with(Constants.foresightConfig.maxPathSpeed.at(partnerSpeed));
    }

    // Off the walls so there is room to turn.
    public Path partnerBack() {
        return Paths.line(partnerIntake, partnerBack).constant(partnerBack);
    }

    public Path shootPartner() {
        double reverseTangent = direction(shootPartner, partnerBack);
        return Paths.line(partnerBack, shootPartner).heading(
                Interpolator.piecewise()
                        .until(0.25, Interpolator.linear(partnerBack.heading(), reverseTangent))
                        .until(1, Interpolator.constant(reverseTangent)));
    }

    // Tangent, then straighten out with the flower.
    public Path moveToSecondFlower() {
        double tangent = direction(shootPartner, moveToSecondFlower);
        return Paths.line(shootPartner, moveToSecondFlower).heading(
                Interpolator.piecewise()
                        .until(0.5, Interpolator.constant(tangent))
                        .until(0.9, Interpolator.linear(tangent, moveToSecondFlower.heading()))
                        .until(1, Interpolator.constant(moveToSecondFlower)));
    }

    public Path intakeSecondFlower() {
        return Paths.line(moveToSecondFlower, intakeSecondFlower).constant(intakeSecondFlower);
    }

    public Path secondFlowerBack() {
        return Paths.line(intakeSecondFlower, secondFlowerBack).constant(secondFlowerBack);
    }

    // Back to the same spot as the partner shot.
    public Path shootSecondFlower() {
        double reverseTangent = direction(shootPartner, secondFlowerBack);
        return Paths.line(secondFlowerBack, shootPartner).heading(
                Interpolator.piecewise()
                        .until(0.4, Interpolator.linear(secondFlowerBack.heading(), reverseTangent))
                        .until(1, Interpolator.constant(reverseTangent)));
    }

    public Path parkPath() {
        double startHeading = direction(shootPartner, secondFlowerBack);
        return Paths.line(shootPartner, parkPath).heading(
                Interpolator.piecewise()
                        .until(0.4, Interpolator.linear(startHeading, parkPath.heading()))
                        .until(1, Interpolator.constant(parkPath)));
    }

    private double direction(Pose from, Pose to) {
        return Math.atan2(to.y() - from.y(), to.x() - from.x());
    }

    private Command shoot(double ms) {
        return sequential(
                instant(robot::shoot),
                waitMs(ms),
                instant(robot.blocker::close),
                instant(robot::stopIntake));
    }

    // Moves on after the timeout if a wall or flower stops the robot short of the end.
    private Command followIntake(Path path, double timeoutMs) {
        return race(follow(follower, path), waitMs(timeoutMs));
    }

    private void setPathSpeed(double speed) {
        Constants.foresightConfig.maxPathSpeed.set(speed);
    }

    // Runs the action once the current path passes t (0 to 1).
    private Command atT(double t, Runnable action) {
        return sequential(waitUntil(() -> follower.parametricCompletion() >= t), instant(action));
    }

    private Command autoRoutine() {
        return sequential(
                // preload
                instant(() -> robot.shooter.setOn(true)),
                waitMs(2300),
                shoot(preloadShootMs),

                // garden
                instant(robot.intake::in),
                waitMs(200),
                followIntake(gardenIntake(), 1000),
                waitMs(intakeMs),
                follow(follower, gardenBack()),

                // first flower
                parallel(
                        follow(follower, firstFlower()),
                        atT(0.4, robot::stopIntake),
                        atT(0.6, () -> setPathSpeed(sprintEndSpeed)), // early, it mostly coasts down
                        atT(0.7, robot.flower::deploy)),
                instant(() -> setPathSpeed(ForesightConfig.Constraint.NONE)),
                waitMs(1050),
                shoot(shootMs),
                instant(robot.intake::in),
                followIntake(firstFlowerIntake(), 1000),
                waitMs(1750),
                shoot(1500),
                follow(follower, firstFlowerBack()),
                instant(robot.flower::retract),

                // partner
                follow(follower, moveToPartner()),
                instant(robot.intake::in),
                followIntake(partnerIntake(), 2000),
                instant(robot::stopIntake),
                follow(follower, partnerBack()),
                follow(follower, shootPartner()),
                waitMs(settleMs),
                shoot(shootMs),

                // second flower
                parallel(
                        follow(follower, moveToSecondFlower()),
                        atT(0.5, robot.flower::deploy)),
                instant(robot.intake::in),
                followIntake(intakeSecondFlower(), 1000),
                waitMs(intakeMs),
                follow(follower, secondFlowerBack()),
                instant(robot.flower::retract),
                instant(robot::stopIntake),
                follow(follower, shootSecondFlower()),
                waitMs(settleMs),
                shoot(shootMs),

                // park, everything off but still holding position
                instant(() -> robot.shooter.setOn(false)),
                follow(follower, parkPath()),
                instant(robot.turret::disable),
                hold(follower, parkPath)
        );
    }

    @Override
    public void init() {
        RobotConstants.alliance = Alliance.RED;
        robot = new Robot(hardwareMap);
        follower = robot.follower;
        follower.setPose(startPose);
        robot.shooter.setOn(false);
        robot.flower.retract();
        robot.blocker.close();
        robot.turret.track();
    }

    // Turret homes, then tracks the goal.
    @Override
    public void init_loop() {
        robot.update();
        telemetry.addData("Turret homed", robot.turret.isHomed());
        telemetry.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    // The speed limit is shared with the other autos, so clear it if stopped mid path.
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
        telemetry.addData("Shooter rpm", robot.shooter.getRpm());
        telemetry.addData("Shooter target", robot.shooter.getTargetRpm());
        telemetry.update();
    }
}
