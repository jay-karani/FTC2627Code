package org.firstinspires.ftc.teamcode.opModes;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.voltageReadMs;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsys;

import java.util.List;

// Turret only. Set targetDeg and turretP/D/F from Panels, back to rehome.
@Configurable
@TeleOp(name = "Turret Tuner")
public class TurretTuner extends OpMode {
    public static double targetDeg = 0;

    private final Pose origin = new Pose(0, 0);
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private List<LynxModule> hubs;
    private VoltageSensor battery;
    private TurretSubsys turret;
    private Telemetry tele;
    private double voltage;

    @Override
    public void init() {
        tele = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = hardwareMap.voltageSensor.iterator().next();
        voltage = battery.getVoltage();
        turret = new TurretSubsys(hardwareMap);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        if (voltageTimer.milliseconds() > voltageReadMs) {
            voltage = battery.getVoltage();
            voltageTimer.reset();
        }

        if (gamepad1.backWasPressed()) turret.rehome();
        turret.toAngle(targetDeg);
        turret.update(origin, 0, origin, voltage);

        tele.addData("Turret deg", turret.getAngleDeg());
        tele.addData("Turret target", turret.getTargetDeg());
        tele.addData("Error deg", turret.getTargetDeg() - turret.getAngleDeg());
        tele.addData("Homed", turret.isHomed());
        tele.addData("Voltage", voltage);
        tele.addData("Loop ms", loopTimer.milliseconds());
        loopTimer.reset();
        tele.update();
    }
}
