package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FL Motor");
        c.frontRightName.set("FR Motor");
        c.backLeftName.set("BL Motor");
        c.backRightName.set("BR Motor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("Pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-2.692913);
        c.yPodOffset.set(0.9713109451121156); //0.22343882546497246
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.24764487366128224);
                Controller secondaryTranslationalForward = Controller.proportional(0.09149816362494897);
                Controller primaryTranslationalLateral = Controller.proportional(0.3391465598888951);
                Controller secondaryTranslationalLateral = Controller.proportional(0.12530559171596625);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011134370667194107));
                c.brake.set(Controller.proportionalFeedforward(0.00946421506711499));

                c.headingFeedback.set(Controller.proportional(1.5057980517124163));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06041495797304847, 0.003573799584941362));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10197131613180417, 0.0736996998426927));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016757184085109185, 0.001924102914089908));

                c.maxAchievableForwardVelocity.set(84.22879312271573);
                c.maxAchievableStrafeVelocity.set(74.8094326686672);
                c.naturalForwardDeceleration.set(28.836064542387234);
                c.naturalStrafeDeceleration.set(57.523649958768296);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(new PinpointLocalizer(h, localizerConfig), new Mecanum(h, drivetrainConfig), new Foresight(foresightConfig));
    }
}