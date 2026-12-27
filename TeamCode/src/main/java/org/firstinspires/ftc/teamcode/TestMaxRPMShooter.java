package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.teamcode.TimerImplement;

@TeleOp(name = "Test Max RPM Model", group = "Testing")
public class TestMaxRPMShooter extends OpMode {
    MotorsBioBuzz motors;
    TimerImplement shootTimer;
    DiffySwerveDriver swerve;

    // Manual Inputs to test
    double manualTargetX = 2.0; // Distance in meters
    double manualTargetY = 1.0; // Height in meters
    double maxDiff = 0.5; // Max height offset (only used for the old model)

    // Variables that will actually be fed to the math
    double activeTargetX = 2.0;
    double activeTargetY = 1.0;

    // Mode toggles
    boolean useMaxRPM = true;
    boolean autoAim = true;
    boolean useAprilTag = false;

    // Shooting sequence variables
    boolean shootingSequence;
    boolean startShootingSequence;
    int shotNum = 0;

    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);
        shootTimer = new TimerImplement();

        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", "Ready to test");
        telemetry.addLine("Gamepad 1 'A': Toggle Auto Aim");
        telemetry.addLine("Gamepad 1 'B': Toggle AprilTag vs Manual Target");
        telemetry.addLine("Gamepad 2 'Y': Toggle Max RPM vs Max Height Model");
        if (gamepad1.xWasPressed()) {
            motors.blueTeam = !motors.blueTeam;
        }
        if (motors.blueTeam) {
            telemetry.addData("We are: ", "Blue Team");
        } else {
            telemetry.addData("We are: ", "Red Team");
        }
        telemetry.update();
    }
    /*
     * ==========================================
     * DRIVER CONTROLS / TESTING CONTROLS
     * ==========================================
     * GAMEPAD 1:
     * - A: Toggle Auto Aim (On/Off)
     * - B: Toggle Target Source (AprilTag vs Manual D-Pad)
     * - X: Trigger Shoot Sequence (Waits for RPM, then feeds)
     *
     * GAMEPAD 2:
     * - Y: Toggle Shooting Model (Max RPM vs Max Height)
     * - X: Toggle Turret Auto Center;
     *
     * - D-Pad Up/Down: Increase/Decrease Manual Target Height (Y)
     * - D-Pad Left/Right: Decrease/Increase Manual Target Distance (X)
     *
     * NOTE: If AprilTag mode is on but no tag is seen,
     * it will automatically fall back to the Manual D-Pad values.
     * ==========================================
     */
    double offsetX = 0.2;
    double offsetY = 0.25;
    boolean autoTurret;
    double turretPower;
    @Override
    public void loop() {
        shootTimer.setTimer(getRuntime(), 1);
        if (gamepad2.xWasPressed()) {
            autoTurret = !autoTurret;
        }
        turretPower = gamepad2.left_stick_x;
        //Turret Logic
        if (autoTurret) {
            //Auto Center turret
            motors.updateTurret(swerve.angularRate());
            motors.aimTurret();;
            telemetry.addData("Horizontal Distance is", motors.finalHorizontalDist);
            telemetry.addData("Auto Centering", "");
            telemetry.addData("Turret Error is", (motors.getRobotAprilPos()[3]));
            telemetry.addData("Using the Feed forward", motors.useTurretFeedForward);
        } else {
            //Manual Center Fallback
            motors.runTurret(turretPower);
            telemetry.addData("Manual Centering", "");
        }

        // --- MUST READ TAGS FIRST ---
        motors.readTags();
        telemetry.addData("Horizontal dist", motors.finalHorizontalDist);
        telemetry.addData("Vertical dist", motors.finalVerticalDist);

        // --- CONTROLS ---
        if (gamepad1.aWasPressed()) {
            autoAim = !autoAim;
        }
        if (gamepad1.bWasPressed()) {
            useAprilTag = !useAprilTag;
        }
        if (gamepad2.yWasPressed()) {
            useMaxRPM = !useMaxRPM;
        }
        if (gamepad1.leftBumperWasPressed()) {
            offsetX -= 0.05;
        }
        if (gamepad1.rightBumperWasPressed()) {
            offsetX += 0.05;
        }
        telemetry.addData("Offset X", offsetX);
        if (gamepad2.leftBumperWasPressed()) {
            offsetY -= 0.05;
        }
        if (gamepad2.rightBumperWasPressed()) {
            offsetY += 0.05;
        }
        telemetry.addData("Offset Y", offsetY);
        // Adjust Manual Target Distance (X)
        if (gamepad2.dpadRightWasPressed()) manualTargetX += 0.1;
        if (gamepad2.dpadLeftWasPressed()) manualTargetX -= 0.1;

        // Adjust Manual Target Height (Y)
        if (gamepad2.dpadUpWasPressed()) manualTargetY += 0.1;
        if (gamepad2.dpadDownWasPressed()) manualTargetY -= 0.1;

        // --- DETERMINE ACTIVE TARGET ---
        if (useAprilTag && motors.detectedAprilTag()) {
            // Use the values calculated in motors.readTags() with the camera offset math
            // Adding the +0.15m offset from your old code to account for physical geometry
            activeTargetX = motors.finalHorizontalDist + offsetX;
            activeTargetY = motors.finalVerticalDist + offsetY;
        } else {
            // Fallback to manual inputs if no tag is seen or mode is off
            activeTargetX = manualTargetX;
            activeTargetY = manualTargetY;
        }

        // --- SHOOTER LOGIC ---
        if (autoAim) {
            if (useMaxRPM) {
                // NEW: Calculate purely based on maximizing RPM
                motors.calculateMaxRPMShot(activeTargetX, activeTargetY);
            } else {
                // OLD: Calculate based on Max Height constraint
                motors.updateShooter(activeTargetX, activeTargetY, maxDiff);
            }

            // Output to motors
            motors.runShooterRPM(-motors.getTargetFlywheel() * 10 / 8);
            motors.setHoodAngle(motors.getHoodDeg());
        } else {
            // Manual Mode (Safety fallback)
            motors.runShooterRPM(0);
            motors.setHoodAngle(62); // Default safe angle
        }

        // --- SHOOTING SEQUENCE ---
        if (gamepad1.xWasPressed()) {
            startShootingSequence = true;
        }

        if (startShootingSequence) {
            // Wait for flywheel to reach target speed
            double currentMotorRPM = Math.abs(motors.getShooterRPM());
            double targetMotorRPM = Math.abs(-motors.getTargetFlywheel() * 10 / 8);

            if (Math.abs(currentMotorRPM - targetMotorRPM) <= 50) {
                startShootingSequence = false;
                shootingSequence = true;
                shootTimer.resetTimer();
                shotNum++;
            }
        }

        if (shootingSequence) {
            if (!shootTimer.timeMet) {
                motors.powerTransfer(1); // Feed the ball
            } else {
                motors.powerTransfer(0); // Stop feeding
                shootingSequence = false;
            }
        }

        // --- TELEMETRY ---
        telemetry.addData("Model", useMaxRPM ? "CAPPED (Max RPM)" : "IDEAL (Max Height)");
        telemetry.addData("Auto Aim", autoAim);
        telemetry.addData("Target Source", useAprilTag ? (motors.detectedAprilTag() ? "APRIL TAG" : "TAG NOT SEEN - MANUAL") : "MANUAL");

        telemetry.addLine("--- ACTIVE TARGET ---");
        telemetry.addData("Distance (X)", "%.2f m", activeTargetX);
        telemetry.addData("Height (Y)", "%.2f m", activeTargetY);

        telemetry.addLine("--- OUTPUT ---");
        telemetry.addData("Target Hood Angle", "%.1f deg", motors.getHoodDeg());
        telemetry.addData("Target Flywheel RPM", "%.0f", motors.getTargetFlywheel());
        telemetry.addData("Target Motor RPM", "%.0f", -motors.getTargetFlywheel() * 10 / 8);

        telemetry.addLine("--- ACTUAL ---");
        telemetry.addData("Current Motor RPM", "%.0f", Math.abs(motors.getShooterRPM()));
        telemetry.addData("Ready to Shoot?", Math.abs(Math.abs(motors.getShooterRPM()) - Math.abs(-motors.getTargetFlywheel() * 10 / 8)) <= 50 ? "YES" : "SPINNING UP...");
        telemetry.addData("Shot Number", shotNum);
        motors.update(getRuntime(), swerve.angularRate());
        telemetry.update();
    }
}