package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.HashMap;
import java.util.Map;

public class PedroDiffyDrivetrain implements Drivetrain {

    private final DiffySwerveDriver swerve;

    private final double strafeSign;
    private final double turnSign;
    private final double turnScale;

    private DrivePowers lastPowers = DrivePowers.zero();
    public DrivePowers getLastPowers() {
        return lastPowers;
    }

    public PedroDiffyDrivetrain(
            DiffySwerveDriver swerve,
            double strafeSign,
            double turnSign,
            double turnScale
    ) {
        this.swerve = swerve;
        this.strafeSign = strafeSign;
        this.turnSign = turnSign;
        this.turnScale = turnScale;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {

        lastPowers = powers;

        swerve.driveBot(
                powers.forward(),
                strafeSign * powers.strafe(),
                turnSign * turnScale * powers.turn()
        );

        updateModules();
    }

    @Override
    public void stop() {
        stop(false);
    }

    @Override
    public void stop(boolean brake) {

        swerve.driveBot(0, 0, 0);

        updateModules();
    }
    @Override
    public double maxScaling(
            DrivePowers current,
            DrivePowers delta
    ) {

        // Find the largest permissible scaling of the
        // requested change without exceeding module speed.

        double low = 0;
        double high = 1;

        for (int i = 0; i < 18; i++) {

            double mid = (low + high) / 2.0;

            double f = current.forward()
                    + delta.forward() * mid;

            double s = strafeSign * (
                    current.strafe()
                            + delta.strafe() * mid
            );

            double r = turnSign * turnScale * (
                    current.turn()
                            + delta.turn() * mid
            );

            if (swerve.maxModuleSpeed(f, s, r) <= 1.0) {
                low = mid;
            } else {
                high = mid;
            }
        }

        return low;
    }
    @Override
    public double interpolateVelocity(
            double xRadius,
            double yRadius,
            double theta
    ) {

        double cos = Math.cos(theta);
        double sin = Math.sin(theta);

        return 1.0 / Math.sqrt(
                (cos * cos) / (xRadius * xRadius)
                        + (sin * sin) / (yRadius * yRadius)
        );
    }

    @Override
    public Map<String, Object> debug() {

        Map<String, Object> map = new HashMap<>();

        map.put("forward", lastPowers.forward());
        map.put("strafe", lastPowers.strafe());
        map.put("turn", lastPowers.turn());

        return map;
    }
    private final ElapsedTime moduleTimer = new ElapsedTime();

    private void updateModules() {

        double dt = moduleTimer.seconds();
        moduleTimer.reset();

        // Protect the PID calculation from abnormal loop intervals.
        if (!Double.isFinite(dt) || dt < 0.001 || dt > 0.1) {
            dt = 0.02;
        }

        swerve.updateModules(dt);
    }
}