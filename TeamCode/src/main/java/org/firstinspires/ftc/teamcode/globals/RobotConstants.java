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

    //goals (placeholders, pedro coordinates in inches), goal 1 is used below fieldMidY, goal 2 above
    public static double fieldMidY = 70.75;
    public static final Pose redGoal1 = new Pose(59, 49.5);
    public static final Pose redGoal2 = new Pose(59, 92);
    public static final Pose blueGoal1 = new Pose(82.5, 49.5);
    public static final Pose blueGoal2 = new Pose(82.5, 92);

    //flower intake
    public static final String flowerName = "Flower Servo";
    public static double flowerOpen = 0.5, flowerClosed = 0.95;

    //intake + transfer (6000rpm motor, 3:1 reduction, encoder on motor shaft)
    public static final String intakeName = "Intake Motor";
    public static final String transferName = "Transfer Motor";
    public static DcMotorSimple.Direction intakeDirection = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction transferDirection = DcMotorSimple.Direction.FORWARD;
    public static double feedMaxTicksPerSec = 2800; // 6000rpm * 28 ticks / 60
    public static double feedVelocity = 2400; // ticks/sec, shared by intake and transfer

    //shot blocker
    public static final String blockerName = "Stopper Servo";
    public static double blockerOpen = 0.8, blockerClosed = 0.5;

    //turret (435rpm gobilda = 384.5 ticks/rev, then 154:40)
    public static final String turretName = "Turret Motor";
    public static final String turretSwitchName = "Homing Sensor";
    public static DcMotorSimple.Direction turretDirection = DcMotorSimple.Direction.FORWARD; // positive power must turn counter-clockwise from the top
    public static double turretTicksPerRev = 384.5 * 154.0 / 40.0;
    public static double turretP = 1.0, turretD = 0.05, turretS = 0.08;
    public static double turretToleranceDeg = 1.5;
    public static double turretHomePower = 0.15;
    public static double turretHomeAngleDeg = -135; // angle of the reed switch measured from the front, tune this
    public static double turretOffset = -0.22118; // inches, turret center ahead (+) or behind (-) the robot center

    //shooter (6000rpm motor 1:1, 28 ticks/rev)
    public static final String shooterName = "Shooter Motor";
    public static final String hoodName = "Hood Servo";
    public static DcMotorSimple.Direction shooterDirection = DcMotorSimple.Direction.FORWARD;
    public static double shooterTicksPerRev = 28;
    public static double shooterS = 0.05, shooterV = 0.00017, shooterP = 0.0008;
    public static double hoodMin = 0.673, hoodMax = 0.75;

    //lookup tables (distance in inches -> rpm / hood position), tune in real life
    public static double[] lutDistances = {24, 48, 72, 96, 120};
    public static double[] lutRpms = {2500, 3000, 3500, 4000, 4500};
    public static double[] lutHoods = {0.2, 0.35, 0.5, 0.65, 0.8};
}
