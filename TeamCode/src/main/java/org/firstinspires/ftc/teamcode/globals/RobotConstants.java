package org.firstinspires.ftc.teamcode.globals;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Configurable
public class RobotConstants {
    public enum Alliance { RED, BLUE }
    public static Alliance alliance = Alliance.RED;

    //general
    public static double nominalVoltage = 12.0;
    public static double voltageReadMs = 250; // how often the battery voltage is re-read
    public static double driverHeadingDeg = 0; // direction the driver faces on the pedro field, 0 = looking toward +x

    //goals (placeholders, pedro coordinates in inches), goal 1 is used below fieldMidY, goal 2 above
    public static double fieldMidY = 70.75;
    public static final Pose redGoal1 = new Pose(59, 51.5);
    public static final Pose redGoal2 = new Pose(59, 86.85);
    public static final Pose blueGoal1 = new Pose(82.5, 51.5);
    public static final Pose blueGoal2 = new Pose(82.5, 86.85);

    //flower intake
    public static final String flowerName = "Flower Servo";
    public static double flowerOpen = 0.52, flowerClosed = 0.95;

    //intake + transfer (6000rpm motor, 3:1 reduction, encoder on motor shaft)
    public static final String intakeName = "Intake Motor";
    public static final String transferName = "Transfer Motor";
    public static DcMotorSimple.Direction intakeDirection = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction transferDirection = DcMotorSimple.Direction.REVERSE;
    public static double feedMaxTicksPerSec = 2800; // 6000rpm * 28 ticks / 60
    public static double feedVelocity = 2400; // ticks/sec, shared by intake and transfer, 2800 is full speed, left headroom for battery sag

    //shot blocker
    public static final String blockerName = "Stopper Servo";
    public static double blockerOpen = 0.8, blockerClosed = 0.5;

    //turret (435rpm gobilda = 384.5 ticks/rev, then 154:40)
    public static final String turretName = "Turret Motor";
    public static final String turretSwitchName = "Homing Sensor";
    public static DcMotorSimple.Direction turretDirection = DcMotorSimple.Direction.FORWARD; // positive power must turn counter-clockwise from the top
    public static double turretTicksPerRev = 384.5 * 154.0 / 40.0;
    public static double turretP = 1.3, turretD = 0.04, turretF = 0.12; // F = static friction, min power to break the slip ring free
    public static double turretAimStepDeg = 1; // dpad left/right trim per press
    public static double turretToleranceDeg = 1;
    public static double turretHomePower = 0.2;
    public static double turretSpinPower = 0.4; // full turn back the other way after homing
    public static double turretHomeAngleDeg = 1; // angle of the reed switch measured from the front, tune this
    public static double turretOffset = -0.22118; // inches, turret center ahead (+) or behind (-) the robot center

    //shooter (6000rpm motor 1:1, 28 ticks/rev)
    public static final String shooterName = "Shooter Motor";
    public static final String hoodName = "Hood Servo";
    public static DcMotorSimple.Direction shooterDirection = DcMotorSimple.Direction.FORWARD;
    public static double shooterTicksPerRev = 28;
    public static double shooterEncoderSign = -1; // encoder reads negative when power 1 spins it forward
    public static double shooterToleranceRpm = 100; // close enough to the target to shoot
    public static double shooterSpinUpMs = 1500; // auto gives up waiting for the flywheel after this
    public static double shooterS = 0.09, shooterV = 0.000182, shooterP = 0.0034; // 0.08 0.00019 0.0019
    public static double hoodMin = 0.673, hoodMax = 0.75;

    //lookup tables (distance in inches -> rpm / hood position), tune in real life
    public static double[] lutDistances = {27.8381, 36.2304, 45.9796, 49.5929, 53.8701, 69.3207, 75.7593};
    public static double[] lutRpms = {2830, 2870, 3015, 3040, 3085, 3250, 3270};
    public static double[] lutHoods = {0.75, 0.73, 0.705, 0.70, 0.695, 0.68, 0.685};

    //shooting on the move
    public static boolean sotm = true;
    public static double[] lutFlightDistances = {32.517, 40.2288, 45.7303, 55.2374, 69.3207, 75.7593};
    public static double[] lutFlightTimes = {0.55, 0.535, 0.53, 0.52, 0.55, 0.57}; // seconds from the ball leaving the flywheel to entering the goal, last two are guesses, measure them
    public static double sotmLatency = 0.02; // seconds, turret + pose lag added on top of the flight time, tune while driving
    public static double sotmTurnLead = 0.06; // seconds, how far ahead the turret target leads the robot heading while spinning, 0 turns rotation compensation off

    //light (goBILDA Prism, servo positions that select saved artboards, 500-2500us range)
    public static final String lightName = "Prism";
    public static double lightHomingPos = 0.0075; // artboard 1, flashing red
    public static double lightNormalPos = 0.0125; // artboard 2, solid teal
    public static double lightShootingPos = 0.0025; // artboard 0, gold snakes
}
