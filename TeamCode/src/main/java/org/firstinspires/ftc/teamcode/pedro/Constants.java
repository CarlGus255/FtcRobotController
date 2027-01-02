
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.DiffySwerveDriver;
import org.firstinspires.ftc.teamcode.PedroDiffyDrivetrain;

public class Constants {

    // ---------------------------------------------
    // PINPOINT CONFIGURATION
    // ---------------------------------------------

    public static final PinpointConfig localizerConfig =
            new PinpointConfig(c -> {
                c.name.set("ppo");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.xPodOffset.set(2.656);
                c.yPodOffset.set(0.786);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            });


    // ---------------------------------------------
    // FORESIGHT CONFIGURATION
    // ---------------------------------------------
    /*
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4442242603164948);
                Controller secondaryTranslationalForward = Controller.proportional(0.16412899429609829);
                Controller primaryTranslationalLateral = Controller.proportional(0.523209334587923);
                Controller secondaryTranslationalLateral = Controller.proportional(0.19331186871933645);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.018254954823528048));
                c.brake.set(Controller.proportionalFeedforward(0.015516711599998841));

                c.headingFeedback.set(Controller.proportional(5));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03889409466315339, 0.06845635529328144));

                c.linearBrakeCoefficients.set(Matrix.diag(0.012042030699493394, 0.08265549153889182));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.005290012050842155, 0.0019242033839632355));

                c.maxAchievableForwardVelocity.set(44.90601921628784);
                c.maxAchievableStrafeVelocity.set(49.222141164945285);
                c.naturalForwardDeceleration.set(58.86858719350201);
                c.naturalStrafeDeceleration.set(104.85307891879671);
            }
    );
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4087092967306438);
                Controller secondaryTranslationalForward = Controller.proportional(0.15100716422843086);
                Controller primaryTranslationalLateral = Controller.proportional(0.36902601760061415);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1363452529466322);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017805135464427666));
                c.brake.set(Controller.proportionalFeedforward(0.015134365144763516));
                //HeadingPID.setConstants(0.05, 0.05, 0.01, 0, 0.1, 0.01);
                //Multiply earlier by 6.62 for offsetting? 0.331, 0.331, 0.0662
                c.headingFeedback.set(Controller.proportional(2));
                //c.headingFeedback.set(Controller.pid(0.05, 0.05, 0.01));
                //c.headingFeedback.set(Controller.pid(2, 0.331, 0.0662));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.09107563727846206, 0.022057128542420576));

                c.linearBrakeCoefficients.set(Matrix.diag( 0.09077472822185503, 0.08265549153889182));
                c.quadraticBrakeCoefficients.set(Matrix.diag(7.322441814939918E-4, 0.004662458792042142));

                c.maxAchievableForwardVelocity.set(44.29936026711171);
                c.maxAchievableStrafeVelocity.set(34.58587254669673);
                c.naturalForwardDeceleration.set(51.50596426135905);
                c.naturalStrafeDeceleration.set(60.8587846184705);
            }
    );


    // ---------------------------------------------
    // ROBOT FACTORIES
    // ---------------------------------------------

    public static Localizer createLocalizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }


    public static Drivetrain createDrivetrain(HardwareMap h) {

        DiffySwerveDriver swerve = new DiffySwerveDriver();

        // Initialize motors and modules WITHOUT initializing
        // a second Pinpoint instance.
        swerve.initDriveOnly(h);

        return new PedroDiffyDrivetrain(
                swerve,
                1.0,   // Strafe sign
                1.0,   // Rotation sign
                1.0    // Rotation scaling
        );
    }


    // ---------------------------------------------
    // FOLLOWER FACTORY
    // ---------------------------------------------

    public static Follower create(
            HardwareMap h,
            Drivetrain drivetrain
    ) {
        return new Follower(
                createLocalizer(h),
                drivetrain,
                new Foresight(foresightConfig)
        );
    }
}
