package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.teamcode.CSVLogger;
import org.firstinspires.ftc.teamcode.teamcode.TimerImplement;

import java.io.IOException;

@TeleOp
public class ShooterCalibration extends OpMode {
    MotorsBioBuzz motors;
    DiffySwerveDriver swerve;
    TimerImplement shootTimer;
    CSVLogger logger;
    Pose3D lastPos;
    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);

        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);

        shootTimer = new TimerImplement();

        try {
            logger = new CSVLogger(
                    "Shooter Calibration",
                    "Flywheel RPM",
                    "Shot Number",
                    "Hood angle"
            );
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.leftBumperWasPressed()) {
            hoodAngle -= 0.5;
        }
        if (gamepad1.rightBumperWasPressed()) {
            hoodAngle += 0.5;
        }
        telemetry.addData("Hood angle is", hoodAngle);
        telemetry.addData("Servo set position is", motors.hood.getPosition());

        if (gamepad1.xWasPressed()) {
            motors.blueTeam = !motors.blueTeam;
        }
        if (motors.blueTeam) {
            telemetry.addData("We are: ", "Blue Team");
        } else {
            telemetry.addData("We are: ", "Red Team");
        }

        motors.setHoodAngle(hoodAngle);
        motors.transfer = true;
        super.init_loop();
    }

    double hoodAngle = 62;
    double flywheelRPM = 0;
    boolean shootingSequence;
    boolean startShootingSequence;
    double minimumRPM;
    int multiplier = 48;
    int shotNum;
    int startShotNum;
    boolean testAutoShoot;
    boolean testAprilShoot;
    boolean testAprilAdvancedShoot;
    double targetX = 1;
    double targetY = 1.25;
    double maxDiff = 0.05;
    boolean pulseTransfer = false;
    double motorRPM;
    @Override
    public void loop() {
        motors.readTags();
        shootTimer.setTimer(getRuntime(), 2);
        if (gamepad2.bWasPressed()) {
            pulseTransfer = !pulseTransfer;
        }
        if (motors.rPos != null) {
            lastPos = motors.rPos;
        }
        if (gamepad1.aWasPressed()) {
            testAutoShoot = !testAutoShoot;
        }
        telemetry.addData("Test Auto Shoot", testAutoShoot);
        if (gamepad2.aWasPressed()) {
            testAprilShoot = !testAprilShoot;
        }
        telemetry.addData("Test April Shoot", testAprilShoot);
        if (gamepad2.xWasPressed()) {
            testAprilAdvancedShoot = !testAprilAdvancedShoot;
        }
        telemetry.addData("Test April Shoot Advanced", testAprilAdvancedShoot);
        //Adjust Flywheel Velocity
        if (gamepad1.dpadUpWasPressed()) {
            multiplier *= 2;
        }
        if (gamepad1.dpadDownWasPressed()) {
            multiplier /= 2;
        }
        telemetry.addData("Multiplier is", multiplier);

        if (gamepad1.dpadLeftWasPressed()) {
            flywheelRPM += multiplier;
        }
        if (gamepad1.dpadRightWasPressed()) {
            flywheelRPM -= multiplier;
        }


        //Hood Control
        if (gamepad1.leftBumperWasPressed()) {
            hoodAngle -= 0.5;
        }
        if (gamepad1.rightBumperWasPressed()) {
            hoodAngle += 0.5;
        }

        //Change target position
        if (gamepad2.dpadUpWasPressed()) {
            targetY += 0.1;
        }
        if (gamepad2.dpadDownWasPressed()) {
            targetY -= 0.1;
        }
        telemetry.addData("Target Y is", targetY);
        if (gamepad2.dpadLeftWasPressed()) {
            targetX -= 0.1;
        }
        if (gamepad2.dpadRightWasPressed()) {
            targetX += 0.1;
        }
        telemetry.addData("Target X is", targetX);
        if (gamepad2.leftBumperWasPressed()) {
            maxDiff -= 0.1;
        }
        if (gamepad2.rightBumperWasPressed()) {
            maxDiff += 0.1;
        }
        telemetry.addData("Max diff is", maxDiff);
        if (gamepad2.leftTriggerWasPressed()) {
            motors.changeRPMOffset(-50);
        }
        if (gamepad2.rightTriggerWasPressed()) {
            motors.changeRPMOffset(50);
        }
        telemetry.addData("RPM offset is", motors.rpmOffset);

        motorRPM = flywheelRPM * 10/8;

        //Power Shooter
        if (testAutoShoot && !testAprilShoot) {
            motors.updateShooter(targetX, targetY, maxDiff);
            motors.runShooterRPM(-motors.getTargetFlywheel() * 10/8);
            motors.setHoodAngle(motors.getHoodDeg());
            telemetry.addData("Set Hood Angle is", motors.getHoodDeg());
            telemetry.addData("Set Motor RPM is", motors.getTargetFlywheel());
        } else if (testAutoShoot && testAprilShoot && !testAprilAdvancedShoot) {
            motors.updateShooter(motors.finalHorizontalDist + 0.15, motors.finalVerticalDist, maxDiff);
            motors.runShooterRPM(-motors.getTargetFlywheel() * 10/8);
            motors.setHoodAngle(motors.getHoodDeg());
            telemetry.addData("Set Hood Angle is", motors.getHoodDeg());
            telemetry.addData("Set Motor RPM is", motors.getTargetFlywheel());
        } else if (testAutoShoot && testAprilShoot && testAprilAdvancedShoot) {
            motors.updateShooter(motors.finalHorizontalDist + 0.15, motors.finalVerticalDist, maxDiff);
            motors.runShooterRPM(-motors.optimalFlyVel * 10/8);
            motors.setHoodAngle(motors.updateHood(motors.finalHorizontalDist + 0.15, motors.finalVerticalDist, Math.abs(motors.getShooterRPM()) * 8/10));
            telemetry.addData("Set flywheel is", -motors.optimalFlyVel);
            telemetry.addData("Set hood is", motors.updateHood(motors.finalHorizontalDist + 0.15, motors.finalVerticalDist, Math.abs(motors.getShooterRPM()) * 8/10));
            telemetry.addData("Current RPM", Math.abs(motors.getShooterRPM()) * 8/10);
        }
        else {
            motors.runShooterRPM(motorRPM);
            motors.setHoodAngle(hoodAngle);
            telemetry.addData("Set Hood Angle is", hoodAngle);
            telemetry.addData("Set Motor RPM is", -flywheelRPM);
        }

        //Start the shooting sequence
        if (gamepad1.xWasPressed()) {
            startShootingSequence = true;
        }
        telemetry.addData("Start shooting sequence", startShootingSequence);
        telemetry.addData("Shooter Error", Math.abs(motors.getShooterRPM() - motorRPM));
        //Wait for it to be in range before starting
        if (startShootingSequence) {
            if ((Math.abs(motors.getShooterRPM() - motorRPM) <= 35)) {
                startShootingSequence = false;
                shootingSequence = true;
                shootTimer.resetTimer();
                minimumRPM = motors.getShooterRPM();
                startShotNum = shotNum;
            }
        }
        //While shooting
        if (shootingSequence) {
            telemetry.addData("RPM met", "");
            if (!shootTimer.timeMet) {
                //Run transfer and record lowest velocity for rpm min
                if (pulseTransfer) {
                    motors.oscillateTransfer();
                } else {
                    motors.powerTransfer(1);
                }
                if (startShotNum == shotNum) {
                    shotNum++;
                }
                if (motors.getShooterRPM() > minimumRPM) {
                    minimumRPM = motors.getShooterRPM();
                }
            } else {
                //End sequence
                motors.powerTransfer(0);
                shootingSequence = false;
            }
        } else {
            motors.powerTransfer(gamepad1.left_trigger - gamepad1.right_trigger);
        }
        telemetry.addData("Lowest RPM is", -minimumRPM * 8/10);

        //See april tags and report values

        telemetry.addData("April tag x is", motors.getRobotAprilPos()[0]);
        telemetry.addData("April tag y is", motors.getRobotAprilPos()[1]);
        telemetry.addData("April tag z is", motors.getRobotAprilPos()[2]);
        telemetry.addData("April tag yaw is", motors.getRobotAprilPos()[3]);
        telemetry.addData("April tag pitch is", motors.getRobotAprilPos()[4]);
        telemetry.addData("April tag x is", motors.getRobotAprilPos()[5]);

        telemetry.addData("Robot Positions are", motors.rTranslation);
        telemetry.addData("Robot Angles are", motors.rYPR);

        telemetry.addData("FinalVerticalDist", motors.finalVerticalDist);
        telemetry.addData("FinalHorizontalDist", motors.finalHorizontalDist);

        telemetry.addData("Shot number", shotNum);
        motors.update(getRuntime(), swerve.angularRate());

        logger.log(-motors.getShooterRPM() * 8/10, shotNum, hoodAngle);
    }

    @Override
    public void stop() {
        logger.close();
        super.stop();
    }
}
