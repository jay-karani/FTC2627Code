package org.firstinspires.ftc.teamcode.globals;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.*;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.util.InterpLUT;

import java.util.ArrayList;
import java.util.List;

public class Robot {
    // Last known pose, carries over from auto into teleop (statics live until the app restarts).
    public static Pose savedPose = new Pose(0, 0, 0);

    public final Follower follower;
    public final FlowerIntakeSubsys flower;
    public final IntakeSubsys intake;
    public final TransferSubsys transfer;
    public final BlockerSubsys blocker;
    public final TurretSubsys turret;
    public final ShooterSubsys shooter;
    public final LightSubsys light;

    private final List<LynxModule> hubs;
    private final VoltageSensor battery;
    private final Timer voltageTimer = new Timer();
    private double voltage;
    private final InterpLUT flightLUT = new InterpLUT(lutFlightDistances, lutFlightTimes);
    private double distance = 0, aimDistance = 0, leadTime = 0;
    private Pose aimPoint = new Pose(0, 0);
    private final List<double[]> trail = new ArrayList<>();

    public Robot(HardwareMap hwMap) {
        Scheduler.reset();
        hubs = hwMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = hwMap.voltageSensor.iterator().next();
        voltage = battery.getVoltage();

        follower = Constants.create(hwMap);
        flower = new FlowerIntakeSubsys(hwMap);
        intake = new IntakeSubsys(hwMap, voltage);
        transfer = new TransferSubsys(hwMap, voltage);
        blocker = new BlockerSubsys(hwMap);
        turret = new TurretSubsys(hwMap);
        shooter = new ShooterSubsys(hwMap);
        light = new LightSubsys(hwMap);
    }

    // Call once per loop: bulk read, voltage, follower, commands, then turret and shooter.
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        if (voltageTimer.milliseconds() > voltageReadMs) {
            voltage = battery.getVoltage();
            voltageTimer.reset();
        }

        follower.update();
        Scheduler.execute();

        Pose robot = follower.pose();
        savedPose = robot;
        double h = robot.heading();
        Pose turretPose = new Pose(robot.x() + turretOffset * Math.cos(h), robot.y() + turretOffset * Math.sin(h));
        Pose goal = getGoal(robot.y());
        distance = turretPose.distance(goal);

        // Shooting on the move: aim at the goal shifted back by how far the robot travels while the ball flies.
        aimPoint = goal;
        aimDistance = distance;
        leadTime = 0;
        double turretHeading = h;
        if (sotm) {
            Velocity v = follower.velocity();
            turretHeading = h + v.omega * sotmTurnLead; // also lead the heading so the turret keeps up while the robot spins
            for (int i = 0; i < 3; i++) {
                leadTime = flightLUT.get(aimDistance) + sotmLatency;
                aimPoint = new Pose(goal.x() - v.vx * leadTime, goal.y() - v.vy * leadTime);
                aimDistance = turretPose.distance(aimPoint);
            }
        }

        turret.update(turretPose, turretHeading, aimPoint, voltage);
        shooter.update(aimDistance, voltage);
        light.update(!turret.isHomed(), blocker.isOpen());
        drawPose(robot);
    }

    // Little dot plus a trailing line on the Panels field view.
    private void drawPose(Pose p) {
        if (trail.isEmpty() || Math.hypot(p.x() - trail.get(trail.size() - 1)[0], p.y() - trail.get(trail.size() - 1)[1]) > 1) {
            trail.add(new double[]{p.x(), p.y()});
            if (trail.size() > 300) trail.remove(0);
        }
        FieldManager field = PanelsField.INSTANCE.getField();
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        field.setStyle("#000000", "#000000", 1);
        for (int i = 1; i < trail.size(); i++) {
            field.moveCursor(trail.get(i - 1)[0], trail.get(i - 1)[1]);
            field.line(trail.get(i)[0], trail.get(i)[1]);
        }
        field.setStyle("#3F51B5", "#3F51B5", 1);
        field.moveCursor(p.x(), p.y());
        field.circle(1.5);
        field.update();
    }

    // Goal 1 below the field midline, goal 2 above it.
    private Pose getGoal(double y) {
        boolean red = alliance == Alliance.RED;
        if (y < fieldMidY) return red ? redGoal1 : blueGoal1;
        return red ? redGoal2 : blueGoal2;
    }

    // Pedro field centric, same inputs as follower.manual. Stick up = the direction the driver faces (driverHeadingDeg).
    public void driveFieldCentric(double forward, double strafe, double turn) {
        follower.manual(ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading(), -Math.toRadians(driverHeadingDeg)));
    }

    public double getVoltage() { return voltage; }

    // Real distance to the goal.
    public double getDistance() { return distance; }

    // Distance to the shifted aim point, this is what the rpm and hood tables use.
    public double getAimDistance() { return aimDistance; }

    public double getLeadTime() { return leadTime; }

    public Pose getAimPoint() { return aimPoint; }

    // Intake balls and hold them below the shooter.
    public void startIntake() {
        blocker.close();
        intake.in();
        transfer.idle();
    }

    public void stopIntake() {
        intake.stop();
        transfer.stop();
    }

    // Opens the blocker and feeds balls into the shooter until stopShooting().
    public void shoot() {
        blocker.open();
        intake.in();
        transfer.feed();
    }

    public void stopShooting() {
        blocker.close();
        transfer.idle();
    }
}
