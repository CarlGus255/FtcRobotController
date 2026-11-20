package org.firstinspires.ftc.teamcode;
import android.graphics.Canvas;
import android.graphics.Color;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.teamcode.teamcode.PIDFImplement;
import org.firstinspires.ftc.teamcode.teamcode.TimerImplement;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.opencv.core.Mat;

import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import java.util.ArrayList;


public class MotorsBioBuzz {
    BioBuzzDiffySwerve diffy;
    DcMotorEx shooter;
    //DcMotorEx spindex;
    DcMotorEx intake; // this encoder port will be used for external bore encoder
    TouchSensor indexHomingSwitch;
    PIDFImplement turretPID;
    //VisionPortal webcam;
    // CRServo spindex;
    ArrayList<AprilTagReading> aprilTagReadings = new ArrayList<>();
    ColorSensor spindexColor;

    Servo hood;
    TimerImplement spindexStallTimer;
    TimerImplement spindexValueTimer;
    AprilTagProcessor aprilTag;
    DcMotorEx transferMotorLeft;
    DcMotorEx transferMotorRight;
    CRServo lTurret;
    CRServo rTurret;
    Servo gate;

    boolean blueTeam;

    public void init (HardwareMap hwMap) {
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        /*
        webcam = new VisionPortal.Builder()
                .setCamera(hwMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();

         */

        turretPID = new PIDFImplement();
        turretPID.setConstants(0.1, 0, 0, 0, 0.1, 0.001);

        spindexStallTimer = new TimerImplement();
        spindexValueTimer = new TimerImplement();

        shooter = hwMap.get(DcMotorEx.class, "shooter");
        //spindex = hwMap.get(DcMotorEx.class, "indexer");
        intake = hwMap.get(DcMotorEx.class, "intake");
        hood = hwMap.get(Servo.class, "hood");
        indexHomingSwitch = hwMap.get(TouchSensor.class, "indexSwitch");
        //spindexColor = hwMap.get(ColorSensor.class, "cs");
        spindexColor = hwMap.get(ColorSensor.class, "cs");
        transferMotorLeft = hwMap.get(DcMotorEx.class, "lTransfer");
        transferMotorRight = hwMap.get(DcMotorEx.class, "rTransfer");
        lTurret = hwMap.get(CRServo.class, "lTurret");
        rTurret = hwMap.get(CRServo.class, "rTurret");
        gate = hwMap.get(Servo.class, "gate");


        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Use this encoder for the spindex encoder
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //spindex.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //spindex.setTargetPosition(0);
        //spindex.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);
        //spindex.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        diffy = new BioBuzzDiffySwerve(hwMap);

        //turretRange[0] = -200;
        //turretRange[1] = 200;

        //csHSV = new float[3];
        //csValue = new int[3];

    }

    boolean transfer;
    public void runTransfer(double runPower) {
        transferMotorLeft.setPower(runPower);
        transferMotorRight.setPower(runPower);
    }
    double transferPower = 1;
    public void updateTransfer() {
        if (transfer) {
            runTransfer(transferPower);
        } else {
            runTransfer(0);
        }
    }
    public void changeTransferPower (double change) {
        transferPower = change;
    }



    /**
     * old spindex code
     */
    /*
    double spindexPos;

    //Color Sensor Thresholds - H, S, V, % Confidence H, % Confidence S, % Confidence V
    double[] pollenRangeHSV  = {52.0, 0.554, 0.900, 0.05, 0.10, 0.40};
    double[] blueNectarRangeHSV = {209.5, 0.646, 0.227, 0.05, 0.15, 0.10};
    double[] redNectarRangeHSV = {4.0, 0.57, 0.360, 0.05, 0.15, 0.15};
    double[] homingTapeRangeHSV = {52.5, 0.138, 0.278, 0.10, 0.07, 0.10};
    //Store cell values - 0 -> nothing, 1 -> pollen, 2 -> red Nectar, 3 -> blue Nectar
    int[] cellValues = {0, 0, 0, 0};
    int cellNum = 0;
    double spindexSetPos;
    boolean spindexHoming;

    public void homeSpindex() {
        spindexHoming = true;
        spindexZereod = false;
        runPower = spindexHomingPower;
    }

    double spindexHomingPower = 0.1;
    boolean foundTape;
    int[] csValue;
    float[] csHSV;

    public boolean inRangeHSV(double[] metric, float[] sample) {
        boolean hueInRange = false;
        boolean satInRange = false;
        boolean valueInRange = false;
        double hueDiff;
        double satDiff;
        double valueDiff;
        double percentHue = metric[3];
        double percentSat = metric[4];
        double percentValue = metric[5];
        hueDiff = sample[0] - metric[0];
        if (Math.abs(hueDiff) < (percentHue * 360)) {
            hueInRange = true;
        }
        satDiff = sample[1] - metric[1];
        if (Math.abs(satDiff) < (percentSat * 1)) {
            satInRange = true;
        }
        valueDiff = sample[2] - metric[2];
        if (Math.abs(valueDiff) < (percentValue * 1)) {
            valueInRange = true;
        }
        if (hueInRange && satInRange && valueInRange) {
            return true;
        } else {
            return false;
        }
    }
    public void computeCSHSVValues() {
        csValue [0] = spindexColor.red();
        csValue [1] = spindexColor.green();
        csValue [2] = spindexColor.blue();

        Color.RGBToHSV(csValue[0],csValue[1], csValue[2], csHSV);

        //Color.RGBToHSV(csValue[0], csValue[1], csValue[2], csHSV);
    }
    double ticksPerRev = 537.7 * 14/10;

    public void setSpindexDeg(double pos) {
        spindexSetPos = ((pos/360)*ticksPerRev);
        spindex.setTargetPosition((int) spindexSetPos);
    }
    double spindexSetPosDeg;
    public void runSpindexDeg(double inc) {
        spindexSetPosDeg += inc;
    }
    boolean spindexZereod;
    double spindexError;
    boolean justReachedPos;
    double jamPower;
    double extraSpindex;
    boolean windBack;
    public void updateSpindex() {
        //Updates
        spindexPos = spindex.getCurrentPosition();

        //Correct modes
        if (runPower != 0 || (spindexHoming && !spindexZereod) || jam) {
            if (spindex.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
                spindex.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
        } else {
            if (spindex.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                spindex.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }
        }
        if (jam) {
            if (spindex.getZeroPowerBehavior() == DcMotor.ZeroPowerBehavior.FLOAT) {
                spindex.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
        } else {
            if (spindex.getZeroPowerBehavior() == DcMotor.ZeroPowerBehavior.BRAKE) {
                spindex.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
        }

        //Homing sequence
        if (spindexHoming && !spindexZereod) {
            //Read Color sensor
            computeCSHSVValues();
            //Make sure power is set
            spindex.setPower(spindexHomingPower);
            runPower = 0;
            //Homing Conditions
            if (isTape() && !spindexZereod) {
                spindex.setPower(0);
                spindexSetPosDeg = 0;
                spindexSetPos = 0;
                spindex.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                spindex.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                runSpindexDeg(45);
                //spindexHoming = false;
                spindexZereod = true;
                cellNumRaw = 0;
                setCell = 0;
            }
        }
        else if (spindexHoming && spindexZereod) {
            //After finding position and before homing is finished


            //Search all the cells
            /*
            if (cellNumRaw <= 3) {
                spindexError = Math.abs(spindexPos - spindexSetPos);
                if (spindexError <= 5) {
                    incrementSpindex(1);
                }
                spindex.setPower(0.2 );
                if (spindexError <= 5) {
                    if (cellNumRaw > setCell) {
                        runSpindexDeg(-90);
                        changeCellNum(-1);
                    }
                    if (cellNumRaw < setCell) {
                        runSpindexDeg(90);
                        changeCellNum(1);
                    }
                }
            } else {



                //End sequence
                spindex.setPower(0);
                spindexHoming = false;
            //}
        } else if (runPower != 0) {
            spindex.setPower(runPower);
        } else {
            //Run the spindex
            //Auto rotate when pollen in current slot
            /*
            if (spindexError) < 20) {
                if (isPollen() && !switching) {
                    runSpindexDeg(90);
                }
            }


            // Update target position, should do before the rest of this statement
            if (!jam) setSpindexDeg(spindexSetPosDeg + extraSpindex);

            // Update error
            spindexError = Math.abs(spindexPos - spindexSetPos);

            // Spindex in Range
            if (spindexError < 5) {
                jam = false;
                spindex.setPower(0);

                if (cellNumRaw > setCell) {
                    runSpindexDeg(-90);
                    changeCellNum(-1);
                }
                if (cellNumRaw < setCell) {
                    runSpindexDeg(90);
                    changeCellNum(1);
                }
                //Once it reaches the position the first time, read the current cell
                if (justReachedPos) {
                    if (forward) {
                        readCell();
                    }

                    justReachedPos = false;
                }

                if (windBack) {
                    windBack = false;
                }

            } else {
                // Not in range, jam detection
                spindexStallTimer.setTimer(currentTime, 1);
                jam = !forward && spindexStallTimer.timeMet && spindexError > 20;
                if (forward) {
                    intake.setPower(0.9);
                } else {
                    intake.setPower(0.5);
                }
                if (jam) {
                    jamPower = ((Math.sin(currentTime * 6.28 * 1.5) - 0.4) * 2);
                    if (spindexSetPos > spindexPos + 50) {
                        jamPower = -Math.abs(runPower);
                    }
                    if (spindexPos < spindexSetPos + 40) {
                        jam = false;
                        jamPower = 0;
                        spindex.setPower(0);
                        spindexStallTimer.resetTimer();
                    }
                    spindex.setPower(jamPower);
                } else {
                    runPower = 0;
                    if (forward) {
                        spindex.setPower(0.4);
                    } else {
                        spindex.setPower(0.9);
                    }
                }
            }
        }



        //Update error after pos is set
        spindexError = Math.abs(spindexPos - spindexSetPos);
    }
    int setCell;
    boolean jam = false;
    boolean forward;
    public void readCell() {
        int adjustedCellNum;
        computeCSHSVValues();
        // 0 is nothing, 1 is pollen, 2 is red nectar, 3 is blue nectar
        if (isPollen()) {
            cellValues[cellNum] = 1;
        } else if (isRedNectar()) {
            cellValues[cellNum] = 2;
        } else if (isBlueNectar()) {
            cellValues[cellNum] = 3;
        } else {
            cellValues[cellNum] = 0;
        }
    }
    public int getCurrentCell() {
        return cellValues[cellNum];
    }
    double runPower;
    public void runSpindex(double power) {
        runPower = power;
    }
    public boolean isPollen() {
        return inRangeHSV(pollenRangeHSV, csHSV);
    }
    public boolean hasGameElement() {
        return inRangeHSV(pollenRangeHSV, csHSV) || inRangeHSV(blueNectarRangeHSV, csHSV) || inRangeHSV(redNectarRangeHSV, csHSV);
    }
    public boolean isRedNectar() {
        return inRangeHSV(redNectarRangeHSV, csHSV);
    }
    public boolean isBlueNectar() {
        return inRangeHSV(blueNectarRangeHSV, csHSV);
    }
    public boolean isTape() {
        return inRangeHSV(homingTapeRangeHSV, csHSV);
    }
    public void incrementSpindex(int numInc) {
        forward = true;
        //Double check the current cell before it moves to the next one - don't know if it's going to be okay for multiple increments before next position though :/
        //readCell();
        justReachedPos = true;
        setCell ++;
        spindexStallTimer.resetTimer();
    }
    int cellNumRaw;
    public void changeCellNum(int change) {
        cellNumRaw += change;
        cellNum = Math.floorMod(cellNumRaw - 1, cellValues.length);
    }
    public void decrementSpindex(int numDec) {
        //readCell();
        forward = false;
        justReachedPos = true;
        runSpindexDeg(-90 * numDec);
        changeCellNum(-numDec);
        spindexStallTimer.resetTimer();
        windBack = true;
        setCell --;
    }
    public int cyclesTillNext(int gameElement) {
        int rotationsTillNext = 5;
        for (int i = 0; i < cellValues.length; i++) {
            int index = (cellNum + i) % cellValues.length;
            if (cellValues[index] == gameElement && i < rotationsTillNext) {
                rotationsTillNext = i;
            }
        }
        if (rotationsTillNext != 5) {
            return rotationsTillNext;
        }  else {
            return -1;
        }
    }
    public void selectIntakeEmptyCell() {
        int cycles = cyclesTillNext(0);
        if (hasEmpty()) {
            incrementSpindex(cycles);
        }
    }
    public boolean hasEmpty() {
        if (cyclesTillNext(0) == -1) {
            return false;
        } else {
            return true;
        }
    }

    public void intakeMode (double intakePower) {
        boolean intakeMode = intakePower != 0;
        boolean empty = hasEmpty();
        if (intakeMode && empty) {
            intake.setPower(intakePower);
        } else if (intakeMode && !hasEmpty()) {
            intake.setPower(0);
        }
    }
     */
    public void runShooterRPM (double RPM) {
        shooter.setVelocity(RPM * ((double) 28 /60));
    }

    double turretPower;
    double turretError;
    double deltaTime;
    double lastTime;
    double currentTime;
    public void updateDeltaTime (double currentTime) {
        this.currentTime = currentTime;
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
    }
    public double getDeltaTime () {
        return deltaTime;
    }

    /**
     * Turret Code
     */

    public void runTurret(double power) {
        lTurret.setPower(power);
        rTurret.setPower(power);
    }



    /**
     * Old turret (motor) code
     */

    /*
    boolean manualTurret = true;
    public void debugSetTurretError(double error) {
        turretError = error;
        manualTurret = true;
    }
    double seekTurretPos;
    public void changeTurretPos(double increment) {
        seekTurretPos += increment;
        manualTurret = false;
    }

    double[] turretRange = new double[2];


    double turretGearRatio = 0.2;
    double getTurretPositionDeg() {
        return (turret.getCurrentPosition()*turretGearRatio/383.6) * 360; // from ticks from motor to ticks on output to rev on output to deg on output
    }
    boolean getTurretInBounds() {
        if (getTurretPositionDeg() > turretRange[0] && getTurretPositionDeg() < turretRange[1]) {
            return true;
        } else {
            return false;
        }
    }
    public void updateTurretPower () {
        //Manual override logic
        if (!manualTurret) {
            turretError = seekTurretPos - getTurretPositionDeg();
        }

        turretPower = turretPID.PIDFOutPut(turretError, deltaTime);

        //BoundingLogic
        if ((getTurretPositionDeg() <= turretRange[0] && turretPower < 0) || (getTurretPositionDeg() >= turretRange[1] && turretPower > 0)) {
            turret.setPower(0);
        }
        else {
            turret.setPower(turretPower);
        }


    }
    */

    /**
     *
     * April Tag Code
     *
     */

    public void readTags() {
        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                // cluster.ftcPose gives the 6DOF pose to the center of the Cell opening
                // cluster.metadata.id identifies which of the 4 clusters it is
            }
        }
    }


    /**
     * Old Shooter Code attempt ig
     */
/*
    final double shooterTicksPerRad = 23.09;
    double shooterVelocityRad;
    double optimalAngleDeg = 45;

    public void calculateShooterVel () {

    }

    public void updateShooterVel() {
        //calculateShooterVel();
        shooter.setVelocity(shooterVelocityRad/shooterTicksPerRad);
    }
    public void setManualShooterVel(double increment) {
        shooterVelocityRad += (increment * 3.1415/30);//increments in rpm converting to shooter vel
    }
    double boundFlyVel = 200;
    public double getShooterVelocityRpm () {
        return shooter.getVelocity()/shooterTicksPerRad * 30/3.1415; // converting ticks/second to rev/minute
    }
    public double getSetShooterVelocityRpm () {
        calculateShooterVel();
        return shooterVelocityRad*(30/3.1415);
    }
    double flyVelError;
    public double getError() {
        flyVelError = getShooterVelocityRpm() - getSetShooterVelocityRpm();
        return flyVelError;
    }
    public boolean flyVelInBounds () {
        getError();
        if (flyVelError < boundFlyVel && flyVelError >  -boundFlyVel) {
            return true;
        }
        else {
            return false;
        }
    }
    public int flyVelInBounds01 () {
        if (flyVelInBounds()) {
            return 1;
        }
        else {
            return 0;
        }
    }

 */
    boolean isTilt;
    public boolean hiveIsTilted () {
        return isTilt;
    }
    /*
    public AprilTagProcessor getAprilTagProcessor() {
        return aprilTag;
    }

     */
    double hoodPos;
    double hoodAngle;
    final double hoodLowPos = 0.5; // servo always set to 0.5 as zero -> set at 15 degrees angle (lower limit)
    final double hoodUpperPos = 0.5 + ((double) 30 /360); // Up to 30 degrees more
    public void setHoodAngle (double angle) {
        hoodPos = (angle/360) + 0.5;
        hoodAngle = hoodPos * 360;
        /*
        if (hoodAngle < 15) {
            hoodPos = hoodLowPos;
        }
        if (hoodAngle > 45) {
            hoodPos = hoodUpperPos;
        }
         */
        hood.setPosition(hoodPos);
    }

    double initLaunchVel;
    double shooterRpm;
    public void updateShooter(double xDist, double yDist) {
        /*


         */

    }
    double g = 9.81;
    double angle;
    public void updateLaunchAngle(double xDist, double yDist) {
        shooterRpm = shooter.getVelocity() * 2.143;
        initLaunchVel = 0.003768 * shooterRpm;

        double sqrtContents = (initLaunchVel*initLaunchVel*initLaunchVel*initLaunchVel) - (g * g * xDist * xDist) + (2 * yDist * initLaunchVel * initLaunchVel);
        double numerator = (initLaunchVel*initLaunchVel) - Math.sqrt(sqrtContents);
        double denominator = g * xDist;
        double quotient = numerator/denominator;

        angle = Math.atan(quotient);

        setHoodAngle(angle);
    }
    public double getShooterRPM() {
        return (shooter.getVelocity() * 60/28);
    }
    double maxHeight;
    public void updateShooterRPM(double xDist, double yDist) {
        maxHeight = yDist + 0.2;
        double sqrt = 2 * maxHeight/g;
        double divisor = 2 * Math.sqrt(sqrt);
        //double square =
    }



    public void update(double currentTime) {
        updateDeltaTime(currentTime);
        updateTransfer();
        //updateSpindex();
        //updateShooterVel();
        //updateTurretPower();
    }
}
