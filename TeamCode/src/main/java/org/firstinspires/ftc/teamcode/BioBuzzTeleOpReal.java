package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.teamcode.CSVLogger;
import org.firstinspires.ftc.teamcode.teamcode.PIDFImplement;

import java.io.IOException;

@TeleOp
public class BioBuzzTeleOpReal extends OpMode {
    CSVLogger logger;
    DiffySwerveDriver swerve;
    MotorsBioBuzz motors;
    PIDFImplement turretPID;
    double currentTime;
    boolean setMode;
    double setShooter = -3600;
    private long lastTelemetryUpdate = 0;
    private static final long TELEMETRY_INTERVAL = 100_000_000L; // 100 ms
    boolean shoot;
    boolean autoAim;
    boolean tagFound;
    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);
        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);

        turretPID = new PIDFImplement();
        turretPID.setConstants(-0.015, 0, 0, 0, 0, 0);

        try {
            logger = new CSVLogger(
                    "Homing Values",
                    "LeftValues",
                    "RightValues",
                    "Shooter RPM",
                    "Nectar",
                    "Pollen"
            );
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
        //swerve.leftPod.homePod(5);
        //swerve.rightPod.homePod(5);
    }

    @Override
    public void init_loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;

        swerve.updateSwerve(deltaTime);

        motors.setHoodAngle(56);

        if (gamepad1.xWasPressed()) {
            motors.blueTeam = !motors.blueTeam;
        }
        if (motors.blueTeam) {
            telemetry.addData("We are: ", "Blue Team");
        } else {
            telemetry.addData("We are: ", "Red Team");
        }
    }

    double lastTime;
    boolean homing;
    double deltaTime;
    double offset = 3.5;
    boolean fieldCentric = true;
    double spindexDirection = 0;
    double hoodPos = 56;
    double intakePower;
    double indexPower;
    boolean changeTransfer;
    double turretPower;
    boolean autoTurret = true;
    double xDist;

    @Override
    public void start() {
        motors.openGate();
        super.start();
    }

    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;


        if (gamepad1.xWasPressed()) {
            fieldCentric = !fieldCentric;
        }
        telemetry.addData("Field Centric is", fieldCentric);
        if (gamepad1.aWasPressed()) {
            swerve.resetHeading();
        }
        if (gamepad2.yWasPressed()) {
            motors.toggleGate();
            //if (motors.gate)
        }
        //Intake + Backtake
        motors.runIntake(gamepad2.right_trigger - gamepad2.left_trigger);

        //Home swerves
        if (gamepad1.yWasPressed()) {
            swerve.leftPod.homePod(3);
            swerve.rightPod.homePod(3);
            homing = true;
        }

        /**
         * Driving
         */
        if (!fieldCentric) {
            //Robot Centric
            swerve.driveBot(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * offset);
            telemetry.addData("Robot Centric","");
        } else if (fieldCentric) {
            //Field Centric
            swerve.driveFieldCentric(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * offset);
            telemetry.addData("Field Centric","");
            telemetry.addData("angRateThresh is", swerve.angRateThresh);
        }

        /**
         * PID Tune Logic
         */
        if (swerve.leftPod.rotationPID.getMode() % 4 == 0) {
            telemetry.addData("KP is", swerve.leftPod.rotationPID.getkP());
        }
        if (swerve.leftPod.rotationPID.getMode() % 4 == 1) {
            telemetry.addData("KI is", swerve.leftPod.rotationPID.getkI());
        }
        if (swerve.leftPod.rotationPID.getMode() % 4 == 2) {
            telemetry.addData("KD is", swerve.leftPod.rotationPID.getkD());
        }
        if (swerve.leftPod.rotationPID.getMode() % 4 == 3) {
            telemetry.addData("KF is", swerve.leftPod.rotationPID.getkF());
        }

        //Hood and flywheel and turret logic
        turretPower = gamepad2.left_stick_x;
        telemetry.addData("Turret Power", turretPower);
        if (gamepad2.leftBumperWasPressed()) {
            hoodPos += 2;
        }
        if (gamepad2.rightBumperWasPressed()) {
            hoodPos -= 2;
        }

        //Flower Logic
        if (gamepad1.leftBumperWasPressed()) {
            motors.lowerFlower();
        }
        if (gamepad1.rightBumperWasPressed()) {
            motors.liftFlower();
        }

        //Debug
        //indexPower = gamepad2.right_stick_y;
        //motors.runSpindex(indexPower);



        telemetry.addData("Hood pos is", motors.hoodPos);
        telemetry.addData("Set hood pos is", hoodPos);


        if (gamepad2.dpadLeftWasPressed()) {
            setMode = true;
            setShooter -= 100;
        }
        if (gamepad2.dpadRightWasPressed()) {
            setMode = true;
            setShooter += 100;
            shoot = true;
        }
        if (gamepad2.dpadUpWasPressed()) {
            shoot = !shoot;
        }
        if (gamepad2.bWasPressed()) {
            autoAim = !autoAim;
        }
        if (gamepad2.aWasPressed()) {
            autoTurret = !autoTurret;
        }
        telemetry.addData("Auto Aiming Attempted", autoAim);
        telemetry.addData("Auto Centering Attempted", autoTurret);
        /*
        if (gamepad2.left_stick_y != 0) {
            setMode = false;
        }
         */

        //Determine if its necessary to read tags, then read once in the loop
        if (autoTurret || autoAim) {
            motors.readTags();
            if (motors.detectedAprilTag()) {
                tagFound = true;
            } else {
                tagFound = false;
            }
        }

        //Turret Logic
        if (autoTurret) {
            //Auto Center turret
            motors.manualPowerTurret(turretPower);
            telemetry.addData("Horizontal Distance is", motors.finalHorizontalDist);
            telemetry.addData("Auto Centering", "");
            telemetry.addData("Turret Error is", (motors.getRobotAprilPos()[3]));
            telemetry.addData("Using the Feed forward", motors.useTurretFeedForward);
        } else {
            //Manual Center Fallback
            motors.runTurret(turretPower);
            telemetry.addData("Manual Centering", "");
        }

        //Flywheel and hood logic
        if (shoot && !autoAim) {
            motors.runShooterRPM(setShooter);
            telemetry.addData("Set Shooter RPM is", setShooter);
            motors.setHoodAngle(hoodPos);
        } else if (shoot && autoAim) {
            //Auto Aim Flywheel
            if (tagFound) {
                //If we have april tag values
                //motors.calculateMaxRPMShot(motors.finalHorizontalDist, 1.2);
                xDist = motors.finalHorizontalDist;
                telemetry.addData("APRIL TAG FOUND", "");
            } else {
                //No april tag values
                motors.calculateMaxRPMShot(1.5, 1.2);
                telemetry.addData("APRIL TAG MISSING", "Shooting 1.5 Meters Away");
                telemetry.addData("Manual Centering", "");
            }
            //Update hood and shooter
            //motors.runShooterRPM(-motors.getTargetFlywheel() * 10 / 8);
            motors.runShooterRPM(-motors.rpmForDistance(xDist));
            motors.setHoodAngle(motors.getHoodDeg());
            //telemetry.addData("Set Flywheel RPM is", motors.getTargetFlywheel());
            telemetry.addData("Set Flywheel RPM is", motors.getShooterRPM());
            telemetry.addData("Error is", motors.rpmForDistance(xDist) - motors.getShooterRPM());
        }
         else {
            motors.runShooterRPM(0);
            motors.setHoodAngle(hoodPos);
        }


        motors.update(getRuntime(), swerve.angularRate());
        swerve.updateSwerve(deltaTime);

        telemetry.addData("Robot X is", swerve.robotPos[0]);
        telemetry.addData("Robot Y is", swerve.robotPos[1]);
        telemetry.addData("Robot Heading is", swerve.robotPos[2]);
        telemetry.addData("Angular Rate is", swerve.angularRate());

        telemetry.addData("Left Pod Translation is", swerve.leftPod.translation);
        telemetry.addData("Left Pod Error", swerve.leftPod.homingError);
        telemetry.addData("Left Pod Homing", swerve.leftPod.homing);
        telemetry.addData("Left Pod Homing Count", swerve.leftPod.homingCount);
        telemetry.addData("right Pod Translation is", swerve.rightPod.translation);
        telemetry.addData("right Pod Error", swerve.rightPod.homingError);
        telemetry.addData("Right Pod Homing", swerve.rightPod.homing);
        telemetry.addData("Right Pod Homing Count", swerve.rightPod.homingCount);

        telemetry.addData("Pitch is", motors.aPos[4]);
        telemetry.addData("Turret Angle is", motors.turretPos);

        telemetry.addData("Loop ms", deltaTime * 1000);
        telemetry.addData("Loop hz", 1/deltaTime);


        telemetry.addData("Number of balls", motors.getBallCount());
        telemetry.addData("Largest Ball X", motors.getLargestBallX());
        telemetry.addData("Largest Ball Y", motors.getLargestBallY());
        telemetry.addData("Largest Ball Area", motors.getLargestBallArea());

        if (gamepad2.xWasPressed()) {
            motors.runMid = !motors.runMid;
        }
        if (motors.runMid) {
            telemetry.addData("Running to mid on both", "");
            telemetry.addData("Left servo deg error is", motors.lErrorDeg);
            telemetry.addData("Right servo deg error is", motors.rErrorDeg);
        }


        telemetry.update();
    }
    @Override
    public void stop() {
        logger.close();
        super.stop();
    }
}
