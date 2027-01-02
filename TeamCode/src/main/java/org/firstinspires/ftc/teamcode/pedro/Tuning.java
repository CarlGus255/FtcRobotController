
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class Tuning {

    // ---------------------------------------------
    // PINPOINT CALIBRATION
    // ---------------------------------------------

    @Tuner
    public static Procedure pinpoint() {
        return new PinpointTuner();
    }


    // ---------------------------------------------
    // FORESIGHT AUTOMATIC TUNING
    // ---------------------------------------------

    @Tuner
    public static Procedure foresight() {

        return new ForesightTuner(
                Constants::createLocalizer,
                Constants::createDrivetrain
        );
    }


    // ---------------------------------------------
    // DRIVETRAIN / LOCALIZATION TESTS
    // ---------------------------------------------

    @Tuner
    public static Procedure tests() {

        return new Tests(
                Constants::createDrivetrain,
                Constants::createLocalizer,
                () -> new Foresight(Constants.foresightConfig)
        );
    }
}
