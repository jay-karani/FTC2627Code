package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class Tuning {
    //step 1
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    //step 2
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    //step 3, uncomment after drivetrainConfig and localizerConfig are in Constants
     @Tuner
     public static Procedure foresightTuner() {
         return new ForesightTuner(h -> new PinpointLocalizer(h, Constants.localizerConfig), h -> new Mecanum(h, Constants.drivetrainConfig));
     }



    //step 4, uncomment after foresightConfig is in Constants
     @Tuner
     public static Procedure tests() {
         return new Tests(h -> new Mecanum(h, Constants.drivetrainConfig), h -> new PinpointLocalizer(h, Constants.localizerConfig), () -> new Foresight(Constants.foresightConfig));
     }
}
