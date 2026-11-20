package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.teamcode.CSVLogger;

import java.io.IOException;

@TeleOp
public class BioBuzzTeleOpReal extends OpMode {
    CSVLogger logger;
    DiffySwerveDriver swerve;
    MotorsBioBuzz motors;
    double currentTime;
    boolean setMode;
    double setShooter = -3600;
    private long lastTelemetryUpdate = 0;
    private static final long TELEMETRY_INTERVAL = 100_000_000L; // 100 ms
    boolean shoot;
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(200);
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);
        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);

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

        motors.setHoodAngle(0);

        super.init_loop();
    }

    double lastTime;
    boolean homing;
    double deltaTime;
    double offset = 5;
    boolean fieldCentric = true;
    double spindexDirection = 0;
    double hoodPos = -25;
    double intakePower;
    double indexPower;
    boolean changeTransfer;

    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;


        motors.intake.setPower(gamepad1.left_trigger - gamepad1.right_trigger);
        if (gamepad1.xWasPressed()) {
            fieldCentric = !fieldCentric;
        }
        /*
        if (gamepad1.aWasPressed()) {
            spindexDirection *= -1;
        }
         */
        if (gamepad1.aWasPressed()) {
            swerve.resetHeading();
        }
        if (gamepad2.xWasPressed()) {
            motors.transfer = !motors.transfer;
        }
        if (gamepad2.right_trigger_pressed || gamepad2.left_trigger_pressed) {
            motors.transfer = true;
            motors.changeTransferPower(gamepad2.right_trigger - gamepad2.left_trigger);
        }
        telemetry.addData("Transfer on", motors.transfer);
        telemetry.addData("Transfer Power", motors.transferPower);


        telemetry.addData("Driving speed is", swerve.leftPod.scale);
        if (gamepad1.yWasPressed()) {
            swerve.leftPod.homePod(3);
            swerve.rightPod.homePod(3);
            homing = true;
        }
        if (homing) {

            if (swerve.leftPod.detectedThreshold) {
                //logger.log(swerve.leftPod.heading, swerve.rightPod.heading);
            } else {
            }
            homing = swerve.leftPod.homing;
        } else {
            //swerve.leftPod.vectorPod(Math.toDegrees(Math.atan2((-gamepad1.left_stick_y),gamepad1.left_stick_x)) - offset, Math.sqrt((gamepad1.left_stick_x*gamepad1.left_stick_x)+(gamepad1.left_stick_y*gamepad1.left_stick_y)));
            //swerve.rightPod.vectorPod(-(Math.toDegrees(Math.atan2((-gamepad1.right_stick_y),gamepad1.right_stick_x))) + offset, Math.sqrt((gamepad1.right_stick_x*gamepad1.right_stick_x)+(gamepad1.right_stick_y*gamepad1.right_stick_y)));

            //swerve.vectorBotRough(Math.toDegrees(Math.atan2((-gamepad1.left_stick_y),gamepad1.left_stick_x)), Math.sqrt((gamepad1.left_stick_x*gamepad1.left_stick_x)+(gamepad1.left_stick_y*gamepad1.left_stick_y)), gamepad1.right_stick_x, offset);

            if (!fieldCentric) {
                swerve.driveBot(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * offset);
                telemetry.addData("Robot Centric","");
            } else if (fieldCentric) {
                //swerve.driveFieldCentric(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * offset);
                //swerve.driveBotFieldCentricHeadingLock(-gamepad1.left_stick_y, -gamepad1.left_stick_x, deltaTime);
                //swerve.changeHeading(-gamepad1.right_stick_x * 12);
                swerve.driveBotFieldCentricDriveChangeLock(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x * offset, deltaTime);
                telemetry.addData("Field Centric","");
                telemetry.addData("angRateThresh is", swerve.angRateThresh);
                /*
                //Old bit of tuning code
                if (gamepad2.leftTriggerWasPressed()) {
                    swerve.angRateThresh -= 0.5;
                }
                if (gamepad2.rightTriggerWasPressed()) {
                    swerve.angRateThresh += 0.5;
                }

                 */

            }
            /*
            if (gamepad1.leftBumperWasPressed()) {
                offset -= 1;
            }
            if (gamepad1.rightBumperWasPressed()) {
                offset += 1;
            }
             */

        }

        /**
         * PID Tune Logic
         */
        //swerve.leftPod.rotationPID.tuneConstants(gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed());
        //swerve.leftPod.rotationPID.changeMode(gamepad1.dpadUpWasPressed(), gamepad1.dpadDownWasPressed());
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

        //Hood and flywheel logic
        //motors.setHoodAngle(-gamepad2.left_stick_y * 30);
        if (gamepad2.leftBumperWasPressed()) {
            hoodPos += 5;
        }
        if (gamepad2.rightBumperWasPressed()) {
            hoodPos -= 5;
        }

        //Debug
        //indexPower = gamepad2.right_stick_y;
        //motors.runSpindex(indexPower);


        motors.setHoodAngle(hoodPos);
        telemetry.addData("Hood pos is", motors.hoodPos);
        telemetry.addData("Set hood pos is", hoodPos);
        //PID Tuning
        //swerve.headingPID.tuneConstants(gamepad2.dpadRightWasPressed(), gamepad2.dpadLeftWasPressed());
        //swerve.headingPID.changeMode(gamepad2.dpadUpWasPressed(), gamepad2.dpadDownWasPressed());
        if (swerve.headingPID.getMode() % 4 == 0) {
            telemetry.addData("KP is", swerve.headingPID.getkP());
        }
        if (swerve.headingPID.getMode() % 4 == 1) {
            telemetry.addData("KI is", swerve.headingPID.getkI());
        }
        if (swerve.headingPID.getMode() % 4 == 2) {
            telemetry.addData("KD is", swerve.headingPID.getkD());
        }
        if (swerve.headingPID.getMode() % 4 == 3) {
            telemetry.addData("KF is", swerve.headingPID.getkF());
        }

        //telemetry.addData("Found Tape", motors.foundTape);
        //telemetry.addData("Is Tape", motors.isTape());
        //telemetry.addData("Is game element", motors.hasGameElement());
        //telemetry.addData("Has pollen", motors.isPollen());

        /*
        telemetry.addData("Hue is", motors.csHSV[0]);
        telemetry.addData("Saturation is", motors.csHSV[1]);
        telemetry.addData("Value is", motors.csHSV[2]);
        telemetry.addData("Pollen In Range", motors.inRangeHSV(motors.pollenRangeHSV, motors.csHSV));
        telemetry.addData("Blue Nectar In Range", motors.inRangeHSV(motors.blueNectarRangeHSV, motors.csHSV));
        telemetry.addData("Red Nectar In Range", motors.inRangeHSV(motors.redNectarRangeHSV, motors.csHSV));
        telemetry.addData("Homing Tape In Range", motors.inRangeHSV(motors.homingTapeRangeHSV, motors.csHSV));
         */

        /*
        telemetry.addData("Green is", motors.csValue[1]);
        telemetry.addData("Spindex Homing", motors.spindexHoming);

         */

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
        /*
        if (gamepad2.left_stick_y != 0) {
            setMode = false;
        }
         */
        if (shoot) {
            motors.runShooterRPM(setShooter);
            telemetry.addData("Set Shooter RPM is", setShooter);
        }
         else {
            motors.runShooterRPM(0);
        }


        motors.update(getRuntime());

        swerve.updateSwerve(deltaTime);

            telemetry.addData("Robot X is", swerve.robotPos[0]);
            telemetry.addData("Robot Y is", swerve.robotPos[1]);
            telemetry.addData("Robot Heading is", swerve.robotPos[2]);
            telemetry.addData("Angular Rate is", swerve.angularRate());

            /*
            for (int i = 0; i<motors.cellValues.length; i++) {
                if (motors.cellNum == i) {
                    telemetry.addData("Selected Cell" + i + "Value is", motors.cellValues[i]);
                } else {
                    telemetry.addData("Cell" + i + "Value is", motors.cellValues[i]);
                }
            }

            telemetry.addData("Spindex Encoder", motors.spindexPos);
            //telemetry.addData("Spindex Mode", motors.spindex.getMode());

            telemetry.addData("Spindex set pos is", motors.spindexSetPos);
            telemetry.addData("Jam is", motors.jam);
            telemetry.addData("Homing spindex", motors.spindexHoming);
            telemetry.addData("Error is", motors.spindexError);
            telemetry.addData("Run Mode is", motors.spindex.getMode());
            telemetry.addData("Spindex run power is", motors.runPower);

            telemetry.addData("Shooter RPM is", motors.getShooterRPM());
            telemetry.addData("Delta Time is", deltaTime);

        telemetry.addData("Debug Pollen is", pollen);
        telemetry.addData("setCell is", motors.setCell);
        telemetry.addData("Cell num raw is", motors.cellNumRaw);
             */

            logger.log(0, 0, motors.getShooterRPM(), !pollen, pollen);
            if (gamepad2.aWasPressed()) {
                pollen = !pollen;
            }

            telemetry.update();

    }
    boolean pollen;
    @Override
    public void stop() {
        logger.close();
        super.stop();
    }
}
