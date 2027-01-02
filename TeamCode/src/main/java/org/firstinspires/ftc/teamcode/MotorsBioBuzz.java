package org.firstinspires.ftc.teamcode;
import android.util.Size;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.teamcode.PIDFImplement;
import org.firstinspires.ftc.teamcode.teamcode.TimerImplement;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.BallData;
import com.qualcomm.hardware.limelightvision.LLResultTypes;


public class MotorsBioBuzz {
    DcMotorEx rShoot;
    DcMotorEx intake;
    PIDFImplement turretPID;
    PIDFImplement followerTurretServoPID;
    VisionPortal webcam;
    ColorSensor colorSensor;
    Rev2mDistanceSensor ds;
    Servo hood;
    TimerImplement spindexStallTimer;
    TimerImplement spindexValueTimer;
    AprilTagProcessor aprilTag;
    DcMotorEx transfer;
    DcMotorEx lShoot;
    CRServo lTurret;
    CRServo rTurret;
    Servo gate;
    Servo flowerIntake;
    AnalogInput lTurretAnalog;
    AnalogInput rTurretAnalog;
    Limelight3A ll;
    DataCollection lAnalogData;
    DataCollection rAnalogData;
    boolean blueTeam;
    private Position cameraPosition = new Position(DistanceUnit.INCH,
            0, 0, 12, 0);
    //private YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
    //        0, -60, 0, 0);
    double kF;
    double kP;
    double kI;
    double kD;
    PIDFCoefficients shooterPIDF = new PIDFCoefficients(60, 0, 5, 13);

    public void init (HardwareMap hwMap) {
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                //.setLensIntrinsics(832.189, 823.181, 388.908, 2234.377)
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                //.setCameraPose(cameraPosition, cameraOrientation)
                .build();

        webcam = new VisionPortal.Builder()
                .setCamera(hwMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTag)
                .build();
        //aprilTag.


        turretPID = new PIDFImplement();
        turretPID.setConstants(1.433, 0, 0.0005, 0, 0.1, 0.0005);
        followerTurretServoPID = new PIDFImplement();
        followerTurretServoPID.setConstants(4, 0, 0,0, 0.1, 0.15);

        lAnalogData = new DataCollection();
        rAnalogData = new DataCollection();

        spindexStallTimer = new TimerImplement();
        spindexValueTimer = new TimerImplement();

        lShoot = hwMap.get(DcMotorEx.class, "lShoot");
        lShoot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rShoot = hwMap.get(DcMotorEx.class, "rShoot");
        rShoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rShoot.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPIDF);

        intake = hwMap.get(DcMotorEx.class, "intake");
        hood = hwMap.get(Servo.class, "hood");
        colorSensor = hwMap.get(ColorSensor.class, "cs");
        transfer = hwMap.get(DcMotorEx.class, "transfer");
        lTurret = hwMap.get(CRServo.class, "lTurret");
        rTurret = hwMap.get(CRServo.class, "rTurret");
        flowerIntake = hwMap.get(Servo.class, "flowerIntake");
        gate = hwMap.get(Servo.class, "gate");
        lTurretAnalog = hwMap.get(AnalogInput.class, "lTurretAnalog");
        rTurretAnalog = hwMap.get(AnalogInput.class, "rTurretAnalog");
        ll = hwMap.get(Limelight3A.class, "ll");

        ll.start();
        ll.pipelineSwitch(1);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER); //Use this encoder to manage intake velocity
        lShoot.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lShoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Use this encoder for the turret encoder
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Use this encoder to manage transfer velocity
        rShoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Use this encoder for running shooter RPM
        rShoot.setDirection(DcMotorSimple.Direction.REVERSE); //Reverse shooter directions, reversing both at once reverces turret encoder direction
        lShoot.setDirection(DcMotorSimple.Direction.FORWARD);

        hood.setDirection(Servo.Direction.REVERSE);


        lTurret.setDirection(DcMotorSimple.Direction.REVERSE);
        rTurret.setDirection(DcMotorSimple.Direction.REVERSE);


        kF = getShooterPIDF()[3];
        kP = getShooterPIDF()[0];
        kI = getShooterPIDF()[1];
        kD = getShooterPIDF()[2];
    }
    /**
     * Flower Code
     */
    double flowerDownPos = 0.6;
    boolean flowerDown;
    double flowerUpPos = 0.15;
    boolean flowerUp;
    public void liftFlower() {
        flowerIntake.setPosition(flowerUpPos);
        flowerUp = true;
        flowerDown = false;
    }
    public void lowerFlower() {
        flowerIntake.setPosition(flowerDownPos);
        flowerDown = true;
        flowerUp = false;

    }
    public void toggleFlower() {
        double lastPos = flowerIntake.getPosition();
        if (Double.isNaN(lastPos)) {
            //If it hasn't been given a position, lift
            liftFlower();
            return;
        }
        if (flowerIntake.getPosition() == flowerUpPos) {
            //If its alr up, set down
            lowerFlower();
        }
        if (flowerIntake.getPosition() == flowerDownPos) {
            //If its alr down, set up
            liftFlower();
        }
    }
    /**
     * Gate Code
     */
    double gateClosedPos = 0.1;
    double gateOpenPos = 0.39; //Could get good for shoot pos
    double shootPos = 0.35;
    public void toggleGate() {
        if (gate.getPosition() == gateClosedPos) {
            openGate();
        } else if (gate.getPosition() == gateOpenPos) {
            closeGate();
        } else {
            closeGate();
        }
    }
    public void closeGate() {
        gate.setPosition(gateClosedPos);
    }
    public void openGate() {
        gate.setPosition(gateOpenPos);
    }
    public void setGateShootPos() {
        gate.setPosition(shootPos);
    }

    /**
     * Intake and Transfer Code
     */

    boolean isTransfer = true;
    boolean intaking;

    double transferPower;
    double intakeRPM = 1000; // RPM

    public void runTransfer(double power) {
        transfer.setPower(power);
    }

    public void setTransferOpenLoop(double power) {
        //Make sure it just gets raw power, not encoder power
        if (transfer.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        runTransfer(power);
    }
    public void setTransferVelocity (double rpm) {
        //Make sure we run using velocity not power
        if (transfer.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        double ticksPerSecond = rpm * 145.1 / 60.0;
        transfer.setVelocity(ticksPerSecond);
    }
    public void setIntakePower (double power) {
        //Make sure it just gets raw power, not encoder power
        if (intake.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        intake.setPower(power);
    }
    public void setIntakeVelocity (double rpm) {
        //Make sure we run using velocity not power
        if (intake.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        double ticksPerSecond = rpm * 145.1 / 60.0;
        transfer.setVelocity(ticksPerSecond);
    }
    double intakePower;
    public void runIntake(double intakePower) {
        //Pulling balls in, intaking
        if (intakePower != 0) {
            intaking = true;
        } else {
            setTransferVelocity(0);
            setIntakeVelocity(0);
            intaking = false;
        }
        this.intakePower = intakePower;
    }
    boolean overPossession;
    public void toggleOverPossession() {
        overPossession = !overPossession;
    }
    double overPossesTransferRPM = 250;
    double overPossesIntakeRPM = -250;
    public void updateIntakeTransfer() {
        if (!isTransfer) {
            setTransferOpenLoop(0);
            setIntakePower(0);
            return;
        }
        if (overPossession) {
            //If overposess, keep balls in transfer, throw balls in intake
            closeGate();
            setTransferVelocity(overPossesTransferRPM);
            setIntakeVelocity(overPossesIntakeRPM);
        } else if (shoot) {
            //If shooting, open the gate, run the transfer at full and intake at full, but if needed can reverse intake to not intake more balls ig
            openGate();
            setIntakePower(Math.min(1, Math.max(-1, intakePower*2 + 1)));
            setTransferOpenLoop(1);
        }
        else if (intaking) {
            //closeGate();
            setTransferVelocity(intakeRPM * intakePower);
            setIntakeVelocity(intakeRPM * intakePower);
        }
    }
    boolean shoot;


    /**
     * Turret Code
     */
    final double lAnalogMax = 3.307;
    final double lAnalogMin = 0.035;
    final double lAnalogMid = (lAnalogMax + lAnalogMin)/2;
    final double lAnalogSpread = lAnalogMax - lAnalogMin;
    final double rAnalogMax = 3.305;
    final double rAnalogMin = 0.033;
    final double rAnalogMid = (rAnalogMax + rAnalogMin)/2;
    final double rAnalogSpread = rAnalogMax - rAnalogMin;
    double lAnalog0Offset = lAnalogMid;
    double rAnalog0Offset = rAnalogMid;
    double leftTurretDeg;
    double rightTurretDeg;
    public void zeroTurretPot() {
        lAnalog0Offset = lTurretAnalog.getVoltage();
        rAnalog0Offset = rTurretAnalog.getVoltage();
    }
    public double getLeftTurretPotDeg() {
        double unscaledAdjustedAnalog = lTurretAnalog.getVoltage() - lAnalog0Offset;
        double normalizedAdjustedAnalog = (unscaledAdjustedAnalog/lAnalogSpread);
        leftTurretDeg = normalizedAdjustedAnalog * 360;
        lAnalogData.addDataPoint(leftTurretDeg, currentTime, true);
        return lAnalogData.getLatestPoint();
    }

    public double getRightTurretPotDeg() {
        double unscaledAdjustedAnalog = rTurretAnalog.getVoltage() - rAnalog0Offset;
        double normalizedAdjustedAnalog = (unscaledAdjustedAnalog/rAnalogSpread);
        rightTurretDeg = normalizedAdjustedAnalog * 360;
        rAnalogData.addDataPoint(rightTurretDeg, currentTime, true);
        return rAnalogData.getLatestPoint();
    }
    boolean offsetBacklash;
    double backlashOffsetDeg = 6;
    double backlashOffsetError;
    double backlashDifference;
    public void runOffsetTurret(double power) {
        //Right turret master left turret follower
        backlashDifference = (getRightTurretPotDeg() - getLeftTurretPotDeg());
        backlashOffsetError = (backlashOffsetDeg - backlashDifference)/360;
        double backlashOffsetPower = Math.min(0.25, Math.max(-0.25, followerTurretServoPID.PIDFOutPut(backlashOffsetError, deltaTime)));
        lTurret.setPower(power - backlashOffsetPower);
        rTurret.setPower(power + backlashOffsetPower);
    }

    double servoPos;
    double analogMin = 0.026;
    double analogMax = 3.31;
    double analogMid = (analogMax + analogMin)/2;
    boolean startedRangeFind = true;
    double findPower = 0.08;
    boolean findRange;
    boolean findValues;
    boolean findMid;
    public void toggleFindMid() {
        findMid = !findMid;
    }
    public void findValueRange(
            boolean run,
            boolean findMid,
            AnalogInput analog,
            CRServo servo,
            RangeFinder range
    ) {
        double v = analog.getVoltage();

        if (run) {

            // Initialize calibration
            if (!range.finding) {
                range.analogMin = v;
                range.analogMax = v;
                range.finding = true;
                range.calibrated = false;
            }

            // Track actual voltage range
            range.analogMin = Math.min(range.analogMin, v);
            range.analogMax = Math.max(range.analogMax, v);

            // Rotate servo
            double p = Math.max(-1.0, Math.min(1.0, findPower));
            servo.setPower(p);

        } else {

            // Stop calibration
            if (range.finding) {
                range.finding = false;
                range.calibrated = true;

                range.analogMid =
                        (range.analogMax + range.analogMin) / 2.0;
            }

            // Move to calibrated midpoint
            if (findMid && range.calibrated) {

                double error = range.analogMid - v;

                double dt = deltaTime > 1e-6 ? deltaTime : 0.02;

                double output = turretPID.PIDFOutPut(error, dt);

                output = Math.max(-1.0, Math.min(1.0, output));

                servo.setPower(output);

            } else {
                servo.setPower(0);
            }
        }
    }
    double turretPos;
    double turretGearing = 0.3333;
    final double upperTurretLimit = 180;
    final double lowerTurretLimit = -180;
    boolean runMid;
    public void runTurretMiddle() {
        runMid = true;
    }
    public void runTurret(double power) {
        if (Double.isNaN(power) || Double.isInfinite(power)) power = 0;

        if (power > 0 && turretPos >= upperTurretLimit) power = 0;
        if (power < 0 && turretPos <= lowerTurretLimit) power = 0;

        power = Math.max(-0.5, Math.min(0.5, power));
        lTurret.setPower(power);
        rTurret.setPower(power);
    }
    double turretError;
    double feedForward;
    double feedForwardConstant = 0.00133;
    double manualTurret;
    boolean useTurretFeedForward = true;
    double lErrorDeg;
    double rErrorDeg;
    public void updateTurret(double angularRate) {
        computeTurretHeading();
        feedForward = angularRate;
        if (!runMid && !offsetBacklash) {
            aimTurret();
        } else if (runMid && !offsetBacklash){
            double lError = lAnalogMid - lTurretAnalog.getVoltage();
            double rError = rAnalogMid - rTurretAnalog.getVoltage();
            lTurret.setPower(turretPID.PIDFOutPut(lError, deltaTime));
            rTurret.setPower(turretPID.PIDFOutPut(rError, deltaTime));
            lErrorDeg = lError/lAnalogMax * 360;
            rErrorDeg = rError/rAnalogMid * 360;
            /*
            if (Math.abs(lErrorDeg) <= 0.6 && Math.abs(rErrorDeg) <= 0.6) {
                runMid = false;
            }

             */
        }

    }
    public void manualPowerTurret(double power) {
        manualTurret = power;
    }
    public void computeTurretHeading () {
        turretPos = lShoot.getCurrentPosition() * turretGearing / 8192 * 360;
    }
    double ff;
    public void aimTurret() {
        if (detectedAprilTag()) {
            turretError = -aprilPos[0];
            manualTurret = 0;
        } else {
            turretError = 0;
        }
        ff = useTurretFeedForward ? feedForward * feedForwardConstant : 0;
        double dt = deltaTime > 1e-6 ? deltaTime : 0.02;
        runTurret(turretPID.PIDFOutPut(turretError, dt) + ff + manualTurret);
    }
    public void updateFeedForward () {

    }

    /**
     *
     * LimeLight Code
     *
     */
    private List<BallData> balls = new ArrayList<>();

    private BallData largestBall = null;
    public BallData lowestBall = null;

    private int ballCount = 0;
    private double totalArea = 0;


    // Call every loop
    public void updateBallDetections() {
        // Clear previous frame
        balls.clear();
        largestBall = null;

        ballCount = 0;
        totalArea = 0;

        LLResult result = ll.getLatestResult();

        if (result == null) {
            return;
        }


        int id = 0;

        List<LLResultTypes.DetectorResult> detections =
                result.getDetectorResults();

        if (detections == null) return;

        // Collect every detected ball
        for (LLResultTypes.DetectorResult detector :
                result.getDetectorResults()) {

            double x = detector.getTargetXDegrees();
            double y = detector.getTargetYDegrees();
            double area = detector.getTargetArea();

            BallData ball = new BallData(x, y, area, id++);

            balls.add(ball);

            totalArea += area;

            // Find largest detection
            if (largestBall == null ||
                    ball.area > largestBall.area) {

                largestBall = ball;
            }
            if (lowestBall == null ||
                    ball.y < lowestBall.y) {

                lowestBall = ball;
            }
        }

        ballCount = balls.size();
    }

    public List<BallData> getBalls() {
        return new ArrayList<>(balls);
    }

    public int getBallCount() {
        return ballCount;
    }

    public double getTotalBallArea() {
        return totalArea;
    }

    public BallData getLargestBall() {
        return largestBall;
    }

    public boolean hasBalls() {
        return !balls.isEmpty();
    }

    public double getLargestBallX() {
        return largestBall != null ? largestBall.x : 0;
    }

    public double getLargestBallY() {
        return largestBall != null ? largestBall.y : 0;
    }

    public double getLargestBallArea() {
        return largestBall != null ? largestBall.area : 0;
    }
    //Get the lowest ball for flower intaking
    public BallData getLowestBall() {
        return lowestBall;
    }

    /**
     *
     * April Tag Code
     *
     */
    Pose3D robotPos;
    double[] aPos = new double [6];
    double[] aprilPos = new double[2];
    Pose3D rPos;
    Position rTranslation;
    YawPitchRollAngles rYPR;
    double finalHorizontalDist;
    double finalVerticalDist;
    int numDetections;
    boolean rightTeam;
    public boolean rightTeamTag(String clusterName) {
        if (clusterName == null) return false;

        if (blueTeam) {
            return clusterName.startsWith("B"); // Matches "BLUE SCORING" and "BLUE AUDIENCE"
        } else {
            return clusterName.startsWith("R"); // Matches "RED SCORING" and "RED AUDIENCE"
        }
    }

    public void readTags() {
        numDetections = 0;
        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

                // Check if the cluster belongs to our alliance AND is rotated right-side up (scorable)
                if (rightTeamTag(cluster.metadata.name) && Math.abs(cluster.ftcPose.roll) < 90) {
                    numDetections++;

                    aPos[0] = cluster.ftcPose.x;
                    aPos[1] = cluster.ftcPose.y;
                    aPos[2] = cluster.ftcPose.z;
                    aPos[3] = cluster.ftcPose.yaw;
                    aPos[4] = cluster.ftcPose.pitch;
                    aPos[5] = cluster.ftcPose.roll;

                    rPos = cluster.robotPose;
                    rTranslation = rPos.getPosition();
                    rYPR = rPos.getOrientation();

                    aprilPos[0] = cluster.ftcPose.bearing;
                    aprilPos[1] = cluster.ftcPose.range;

                    // 1. Camera mounting angle (30 degrees tilted UP from horizontal)
                    double pitchRad = Math.toRadians(30);

                    double xCam = cluster.ftcPose.x; // Left/right offset from camera
                    double yCam = cluster.ftcPose.y; // Along camera's tilted line of sight
                    double zCam = cluster.ftcPose.z; // Perpendicular to camera's line of sight

                    // 2. Convert camera-tilted Y and Z into flat horizontal (forward) and vertical (up) distances
                    double flatForward = yCam * Math.cos(pitchRad) - zCam * Math.sin(pitchRad);
                    double flatUp      = yCam * Math.sin(pitchRad) + zCam * Math.cos(pitchRad);

                    // 3. True straight-line horizontal distance on the floor (accounts for off-center shots)
                    double horizontalDistToTag = Math.hypot(flatForward, xCam);

                    // 4. Adjust for physical geometry (measure these once on your robot & field in inches)
                    double shooterForwardOffset = 0.0; // Distance shooter exit is in front of camera lens
                    double camerGroundZ = 0.304; // Shooter exit height minus camera lens height
                    double tagToOpeningHeight    = 0.0; // Vertical distance from tag cluster center to Hive opening

                    finalHorizontalDist = horizontalDistToTag - shooterForwardOffset;
                    finalVerticalDist   = flatUp + tagToOpeningHeight - camerGroundZ;
                }
            }
        }
        seesAprilTag = numDetections != 0;
    }
    boolean seesAprilTag;
    public boolean detectedAprilTag() {
        return seesAprilTag;
    }
    public double[] getRobotAprilPos() {
        return aPos;
    }

    /**
     * Localization
     */
    double absoluteTurretAngle;
    //Localization in CM, X, Y, Z
    final double[] turretPosVector = {10.77, 0, 0}; //Position of the Center of target to the selected point of interest
    double[] cameraPosVector = {5, 0, 8}; // Position of the camera relative to end of the turretPosVector, turret center before angular transform
    double[] convertedCameraPosVector = {Math.cos(absoluteTurretAngle) * cameraPosVector[0], Math.sin(absoluteTurretAngle) * cameraPosVector[1], cameraPosVector[2]}; //Position of the camera relative to end of the turretPosVector, turret center
    double[] hiveVector = {100, 100, 120}; //Offset from the hive to the corner
    double[] aprilVector = {0, 0, 0};
    double[] localizationVector = {0, 0, 0};
    public void updateCameraLocalization () {
        absoluteTurretAngle = turretPos;
        readTags();
        if (detectedAprilTag()) {
            aprilVector[0] = rPos.getPosition().x;
            aprilVector[1] = rPos.getPosition().y;
            aprilVector[2] = rPos.getPosition().z;
        }

        convertedCameraPosVector[0] = Math.cos(absoluteTurretAngle) * cameraPosVector[0];
        convertedCameraPosVector[1] = Math.sin(absoluteTurretAngle) * cameraPosVector[1];
        convertedCameraPosVector[2] = cameraPosVector[2];

        localizationVector[0] = hiveVector[0] - aprilVector[0] - convertedCameraPosVector[0] - turretPosVector[0];
        localizationVector[1] = hiveVector[1] - aprilVector[1] - convertedCameraPosVector[1] - turretPosVector[1];
        localizationVector[2] = hiveVector[2] - aprilVector[2] - convertedCameraPosVector[2] - turretPosVector[2];
    }
    public double[] getLocalizationVector () {
        return localizationVector;
    }
    public double[] getAprilVector() {
        return aprilVector;
    }
    public double[] getConvertedCameraPosVector() {
        return convertedCameraPosVector;
    }
    /**
     * Hood Code
     */
    double hoodPos;
    final double hoodLowAngle = 56;
    final double hoodHighAngle = 75;
    public void setHoodAngle (double angle) {
        if (angle < hoodLowAngle) {
            angle = hoodLowAngle;
        }
        if (angle > hoodHighAngle) {
            angle = hoodHighAngle;
        }
        //Adjust for offset
        angle -= hoodLowAngle;

        //Set direction and scale
        hoodPos = (angle/200) + 0.5;

        hood.setPosition(hoodPos);
    }

    /**
     * Shooter Code
     */
    public void runShooterRPM(double RPM) {
        rShoot.setVelocity(RPM * ((double) 28 / 60));
        lShoot.setPower(rShoot.getPower());
    }
    double initLaunchVel;
    double shooterRpm;
    double verticalShootingOffset = 0.25;
    double hoodAngleDegrees;
    double targetRPM;
    final double shooterHeight = 0.3; //Measurement from shooter to ground
    double rpmOffset;
    public void changeShooterPIDF (double dKP, double dKI, double dKD, double dKF) {
        kP += dKP;
        kI += dKI;
        kD += dKD;
        kF += dKF;
        shooterPIDF = new PIDFCoefficients(kP, kI, kD, kF);
        rShoot.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPIDF);
    }
    public double[] getShooterPIDF () {
        return new double[] {shooterPIDF.p, shooterPIDF.i, shooterPIDF.d, shooterPIDF.f};
    }
    public void changeRPMOffset(double change) {
        rpmOffset += change;
    }
    double optimalFlyVel;
    double optimalHoodAngle;
    boolean hoodLow;
    boolean hoodHigh;
    public void updateShooter(double xDist, double yDist, double maxHeightDiff) {
        verticalShootingOffset = maxHeightDiff;

        // Inputs
        double D = xDist;
        double yf = yDist;
        double H = yf + verticalShootingOffset;
        double y0 = 0.267;
        double g = 9.81;

        // 1. Calculate Hood Angle (in degrees)
        double numerator = 2 * Math.sqrt(H - y0) * (Math.sqrt(H - y0) + Math.sqrt(H - yf));
        double thetaRadians = Math.atan(numerator / D);
        hoodAngleDegrees = Math.toDegrees(thetaRadians);

        // 2. Calculate Flywheel RPM
        double flightTimeFactor = Math.sqrt(H - y0) + Math.sqrt(H - yf);
        double vxSquared = (D * D * g) / (2 * Math.pow(flightTimeFactor, 2));
        double vySquared = 2 * g * (H - y0);
        double v0 = Math.sqrt(vxSquared + vySquared);

        targetRPM = (v0 - 0.343) / 0.001577 + rpmOffset;

        if (hoodAngleDegrees < hoodLowAngle) {
            hoodLow = true;
            hoodAngleDegrees = hoodLowAngle;
        } else {
            hoodLow = false;
        }
        if (hoodAngleDegrees > hoodHighAngle) {
            hoodHigh = true;
            hoodAngleDegrees = hoodHighAngle;
        } else {
            hoodHigh = false;
        }
        if (hoodLow) {
            // If the hood can't get low enough, calculate the RPM to reach the target
            // using the clamped hoodLowAngle.
            double clampedThetaRad = Math.toRadians(hoodAngleDegrees); // hoodAngleDegrees is already clamped to hoodLowAngle
            double denominator = 2 * (D * Math.tan(clampedThetaRad) - (yf - y0));

            // Check if the target is physically reachable at this angle
            if (denominator > 0) {
                double clampedV0 = (D / Math.cos(clampedThetaRad)) * Math.sqrt(g / denominator);
                targetRPM = (clampedV0 - 0.343) / 0.001577 + rpmOffset;
            } else {
                targetRPM = 0; // Target is too close for this flat of an angle (would hit ground first)
            }
            optimalFlyVel = targetRPM;

        } else if (hoodHigh) {
            // If the hood can't get high enough, calculate the RPM to reach the target
            // using the clamped hoodHighAngle.
            double clampedThetaRad = Math.toRadians(hoodAngleDegrees); // hoodAngleDegrees is already clamped to hoodHighAngle
            double denominator = 2 * (D * Math.tan(clampedThetaRad) - (yf - y0));

            if (denominator > 0) {
                double clampedV0 = (D / Math.cos(clampedThetaRad)) * Math.sqrt(g / denominator);
                targetRPM = (clampedV0 - 0.343) / 0.001577 + rpmOffset;
            } else {
                targetRPM = 0;
            }
            optimalFlyVel = targetRPM;

        } else {
            // Ideal angle is within range, keep the originally calculated RPM
            optimalFlyVel = targetRPM;
        }
    }
    public double getHoodDeg() {
        return hoodAngleDegrees;
    }
    public double getTargetFlywheel() {
        return targetRPM;
    }
    public double getOptimalFlyVel() {
        return optimalFlyVel;
    }
    public double updateHood(double xDist, double yDist, double currentFlywheelRPM) {
        double D = xDist;
        double yf = yDist;
        double y0 = 0.267;
        double g = 9.81;

        // 1. Convert current RPM to actual velocity (reverse the tuned equation)
        // Assuming rpmOffset is applied to the RPM
        double v0 = ((currentFlywheelRPM - rpmOffset) * 0.001577) + 0.343;

        // Fail-safe: if the flywheel is spinning too slow to even register, return max angle
        if (v0 <= 0.5) {
            return hoodHighAngle;
        }

        // 2. Set up the quadratic equation: A*x^2 + B*x + C = 0 (where x = tan(theta))
        double A = (g * D * D) / (2 * v0 * v0);
        double B = -D;
        double C = yf - y0 + A;

        double discriminant = (B * B) - (4 * A * C);

        // 3. Check if the target is physically reachable at this RPM
        if (discriminant < 0) {
            // Not enough RPM to reach the target.
            // Return max angle to try and lob it as far as possible.
            return hoodHighAngle;
        }

        // 4. Calculate the two possible angles
        double root1 = (-B - Math.sqrt(discriminant)) / (2 * A); // Flatter trajectory
        double root2 = (-B + Math.sqrt(discriminant)) / (2 * A); // Steeper trajectory

        // Convert to degrees
        double angle1 = Math.toDegrees(Math.atan(root1));
        double angle2 = Math.toDegrees(Math.atan(root2));

        // 5. Choose the flatter angle that is within physical limits
        double optimalAngle;
        if (angle1 >= hoodLowAngle) {
            optimalAngle = angle1; // Use the flatter angle
        } else {
            optimalAngle = angle2; // Flatter angle is too low, use the lob
        }

        // 6. Clamp to physical servo limits
        return Math.max(hoodLowAngle, Math.min(optimalAngle, hoodHighAngle));
    }

    /**
     * Maxed shooter RPM optimized trajectory curve code
     */
    // --- NEW CONSTANTS FOR SHOOTER MODEL ---
    final double MAX_MOTOR_RPM = 5000.0;
    final double GEAR_RATIO = 0.8; // Flywheel spins at 80% of motor
    final double MAX_FLYWHEEL_RPM = MAX_MOTOR_RPM * GEAR_RATIO; // 4000 RPM
    final double FIT_SLOPE = 0.001577;
    final double FIT_INTERCEPT = 0.343;
    final double LAUNCH_HEIGHT_Y0 = 0.267;

    public void calculateMaxRPMShot(double xDist, double yDist) {
        double D = xDist;
        double yf = yDist;

        // 1. Try the flattest angle first (using your actual hoodLowAngle variable, e.g., 56)
        double minAngleRad = Math.toRadians(hoodLowAngle);
        double denom = 2 * (D * Math.tan(minAngleRad) - (yf - LAUNCH_HEIGHT_Y0));

        // 2. Calculate Velocity and RPM for the flat angle
        if (denom > 0) {
            double v0 = (D / Math.cos(minAngleRad)) * Math.sqrt(g / denom);
            double calculatedRPM = (v0 - FIT_INTERCEPT) / FIT_SLOPE + rpmOffset;

            // If we don't hit the motor limit, use this flat shot!
            if (calculatedRPM <= MAX_FLYWHEEL_RPM) {
                hoodAngleDegrees = hoodLowAngle;
                targetRPM = calculatedRPM;
                return; // Exit method
            }

            // We hit the RPM limit! Cap RPM and calculate the steeper angle
            targetRPM = MAX_FLYWHEEL_RPM;
            hoodAngleDegrees = updateHood(xDist, yDist, MAX_FLYWHEEL_RPM);
            return; // Exit method
        }

        // 3. Fallback: Target is too close for the flat angle. We must lob it high.
        // Calculate the exact RPM needed for the MAX angle (using your actual hoodHighAngle variable, e.g., 75)
        double maxAngleRad = Math.toRadians(hoodHighAngle);
        double maxDenom = 2 * (D * Math.tan(maxAngleRad) - (yf - LAUNCH_HEIGHT_Y0));

        hoodAngleDegrees = hoodHighAngle;
        if (maxDenom > 0) {
            double safeV0 = (D / Math.cos(maxAngleRad)) * Math.sqrt(g / maxDenom);
            targetRPM = (safeV0 - FIT_INTERCEPT) / FIT_SLOPE + rpmOffset;
        } else {
            // Target is genuinely impossible (even straight up)
            targetRPM = 0;
        }
    }

    double g = 9.81;
    public double getShooterRPM() {
        return (rShoot.getVelocity() * 60/28);
    }
    double maxHeight;

    /**
     * Single Shot Angle
     */
    // =====================================================================
    //  SINGLE-ANGLE SHOOTER  —  fixed hood, distance -> motor RPM table
    // =====================================================================
    private static final double SHOOTER_CMD_SIGN  = -1.0;
    private static final double SHOOTER_READ_SIGN = -1.0;
    public static final double FIXED_HOOD_ANGLE_DEG = 56.0;

    /** Launch-height -> HIVE opening delta. Retune if you aim at center vs lip. */
    public static final double SHOT_HEIGHT_DELTA_M = 1.061;   // 53.5in - 0.298m

    private static final double MOTOR_TICKS_PER_REV = 28.0;   // goBILDA 5000 series
    private static final double FLYWHEEL_PER_MOTOR  = 0.8;

    /** Your existing fit: v0[m/s] = 0.343 + 0.001577 * motorRPM  (motor RPM!) */
    private static final double Flat_FIT_SLOPE     = 0.001577;
    private static final double SINGLE_FIT_INTERCEPT = 0.343;

    private static final double RPM_TOL_MOTOR = 70.0;
    private static final double AIM_TOL_DEG   = 4.0;
    private static final double MIN_SHOT_DIST_M = 1.30;
    private static final double MAX_SHOT_DIST_M = 2.17;

    // ---- THE TABLE YOU TUNE.  Entries are COMMANDED MOTOR RPM. ----
    // Seeds below are physics-derived for 56 deg / h = 1.061 m.
    // Expect real tuned values to land ~5-12% HIGHER (drag) — see Test 3.
    //private static final double[] CAL_DIST_M    = {1.110, 1.260, 1.645, 1.982, 2.170};
    //private static final double[] CAL_MOTOR_RPM = {3400,  3400,  3727,  4600,  5150};
    //private static final double[] CAL_DIST_M    = {1.10, 1.370, 1.510, 1.605, 1.950, 2.200};
    //private static final double[] CAL_MOTOR_RPM = {3413,  3490,  3525,  3575,  3900, 4100};
    private static final double[] CAL_DIST_M    = {1.21, 1.36, 1.58, 1.84};
    private static final double[] CAL_MOTOR_RPM = {3950, 4000, 4200, 4550};
    private boolean shotReady = false;

    /** Call once in init(), right after hood is configured. */
    public void initFixedHood() {
        setHoodAngle(FIXED_HOOD_ANGLE_DEG);   // -> hoodPos 0.500
    }

    /** Linear interpolation with end-segment extrapolation. */
    public double rpmForDistance(double d) {
        final double[] X = CAL_DIST_M, Y = CAL_MOTOR_RPM;
        int n = X.length;
        if (d <= X[0])         return Y[0] + (d - X[0]) * (Y[1] - Y[0]) / (X[1] - X[0]);
        if (d >= X[n - 1])     return Y[n - 1] + (d - X[n - 1]) * (Y[n - 1] - Y[n - 2]) / (X[n - 1] - X[n - 2]);
        for (int i = 0; i < n - 1; i++) {
            if (d <= X[i + 1]) {
                double t = (d - X[i]) / (X[i + 1] - X[i]);
                return Y[i] + t * (Y[i + 1] - Y[i]);
            }
        }
        return Y[n - 1];
    }

    /** Regenerate seeds if you change angle or height. */
    public static double seedMotorRpmFor(double d, double h) {
        double th = Math.toRadians(FIXED_HOOD_ANGLE_DEG);
        double denom = 2 * Math.cos(th) * Math.cos(th) * (d * Math.tan(th) - h);
        if (denom <= 0) return 0;
        double v0 = Math.sqrt(9.81 * d * d / denom);
        return (v0 - SINGLE_FIT_INTERCEPT) / Flat_FIT_SLOPE;
    }

    /** Sanity check: what exit velocity does a commanded motor RPM imply? */
    public double expectedExitVelocity(double motorRpm) {
        return SINGLE_FIT_INTERCEPT + Flat_FIT_SLOPE * motorRpm;
    }
    public double expectedFlywheelRpm(double motorRpm) {
        return motorRpm * FLYWHEEL_PER_MOTOR;
    }

    /** Main loop entry point. Call every iteration instead of updateShooter(). */
    public void updateSingleAngleShot() {
        readTags();                                   // refresh finalHorizontalDist / aprilPos
        double d = finalHorizontalDist;

        boolean valid = detectedAprilTag()
                && d >= MIN_SHOT_DIST_M && d <= MAX_SHOT_DIST_M;

        if (!valid) {
            targetRPM = 0;
            shotReady = false;
            runShooterRPM(0);
            closeGate();
            return;
        }

        targetRPM = rpmForDistance(d);                // MOTOR rpm
        runShooterRPM(targetRPM);

        double rpmErr = Math.abs(getShooterRPM() - targetRPM);
        shotReady = rpmErr < RPM_TOL_MOTOR && Math.abs(turretError) < AIM_TOL_DEG;

        if (shotReady) openGate(); else closeGate();
    }

    public boolean isShotReady() { return shotReady; }

    /** Bind these to telemetry in your OpMode. */
    public String shotTelemetry() {
        return String.format("D=%.2fm RPM cmd=%.0f act=%.0f err=%.0f hood=%.0f ready=%b",
                finalHorizontalDist, targetRPM, getShooterRPM(),
                getShooterRPM() - targetRPM, FIXED_HOOD_ANGLE_DEG, shotReady);
    }


    /**
     * Updates
     */
    double deltaTime = 0.01;
    double lastTime = 0;
    double currentTime;
    public void updateDeltaTime (double currentTime) {
        this.currentTime = currentTime;
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
    }
    public double getDeltaTime () {
        return deltaTime;
    }

    public void update(double currentTime, double angularRate) {
        updateDeltaTime(currentTime);
        updateIntakeTransfer();
        updateTurret(angularRate);
        updateBallDetections();
        //updateSpindex();
        //updateShooterVel();
        //updateTurretPower();
    }

}
