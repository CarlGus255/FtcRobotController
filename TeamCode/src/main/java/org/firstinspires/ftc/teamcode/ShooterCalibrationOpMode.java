package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

@TeleOp(name = "Shooter Calibration", group = "Test")
public class ShooterCalibrationOpMode extends LinearOpMode {

    private MotorsBioBuzz robot;
    DiffySwerveDriver swerve;

    private File logFile;
    private FileWriter logWriter;
    private boolean logClosed = false;
    private int shotIndex = 0;

    // Manual control state
    private double manualRpm = 3500;
    private double rpmStep   = 50;
    private boolean useTable = true;   // toggle with X

    // Shot timing
    private static final long GATE_OPEN_MS      = 400;
    private static final long RPM_SETTLE_MS     = 2000;
    private static final int  BURST_SHOTS       = 5;
    private static final long BURST_INTERVAL_MS = 700;

    // Button edges
    private boolean pA, pB, pX, pY, pStart;
    private boolean pUp, pDown, pLeft, pRight;
    double dist = 1;

    @Override
    public void runOpMode() {

        robot = new MotorsBioBuzz();
        robot.blueTeam = true;               // change for red alliance
        robot.init(hardwareMap);
        robot.initFixedHood();
        robot.closeGate();
        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);

        // ---- open CSV log ----
        try {
            File dir = hardwareMap.appContext.getExternalFilesDir(null);
            String name = "shooter_cal_" + System.currentTimeMillis() + ".csv";
            logFile = new File(dir, name);
            logWriter = new FileWriter(logFile);
            logWriter.write("ts_ms,shot_idx,mode,dist_m,cmd_rpm,act_rpm,rpm_err,"
                    + "hood_deg,tag,range_m,bearing_deg,notes\n");
            logWriter.flush();
        } catch (IOException e) {
            telemetry.addData("LOG ERROR", e.getMessage());
        }

        telemetry.addData("Log file", logFile != null ? logFile.getName() : "NONE");
        telemetry.addData("A  = single shot", "");
        telemetry.addData("B  = 5-shot burst", "");
        telemetry.addData("X  = toggle TABLE / MANUAL", "");
        telemetry.addData("Y  = mark current distance", "");
        telemetry.addData("Dpad up/down = adjust RPM", "");
        telemetry.addData("Dpad L/R    = step size half/double", "");
        telemetry.addData("START = flush and close log", "");
        telemetry.update();
        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Status", "Waiting for start...");
            if (gamepad1.xWasPressed()) {
                robot.blueTeam = !robot.blueTeam;
            }
            if (robot.blueTeam) {
                telemetry.addData("Blue Team", "");
            } else {
                telemetry.addData("Red Team", "");
            }
            telemetry.update();
            idle();
        }
        robot.transfer = true;
        while (opModeIsActive()) {

            robot.powerTransfer(gamepad1.left_trigger - gamepad1.right_trigger);

            robot.update(getRuntime(), swerve.angularRate());
            robot.readTags();
            robot.aimTurret();


            // ----- pick commanded RPM -----
            boolean haveTag = robot.detectedAprilTag();
            if (haveTag) {
                dist = robot.finalHorizontalDist;
            }
            double cmdRpm = (useTable) ? robot.rpmForDistance(dist) : manualRpm;

            robot.runShooterRPM(-cmdRpm);     // always spun up

            // ----- read buttons with edges -----
            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            boolean start = gamepad1.start;

            if (a && !pA) fireSingleShot(cmdRpm, useTable ? "table" : "manual");
            if (b && !pB) fireBurst(cmdRpm, useTable ? "table" : "manual");
            if (x && !pX) useTable = !useTable;
            if (y && !pY) logMarker();

            if (gamepad1.dpadUpWasPressed())    manualRpm += rpmStep;
            if (gamepad1.dpadDownWasPressed())  manualRpm -= rpmStep;
            if (gamepad1.dpadLeftWasPressed())  rpmStep = Math.max(10, rpmStep / 2);
            if (gamepad1.dpadRightWasPressed()) rpmStep = Math.min(500, rpmStep * 2);
            if (gamepad1.leftBumperWasPressed())  manualRpm -= 10;
            if (gamepad1.rightBumperWasPressed()) manualRpm += 10;

            if (start && !pStart) closeLog();

            pA=a; pB=b; pX=x; pY=y; pStart=start;

            // ----- telemetry -----
            boolean rpmReady = Math.abs(robot.getShooterRPM() + cmdRpm) < 70;
            boolean aimReady = Math.abs(robot.turretError) < 4;
            telemetry.addData("MODE", useTable ? "TABLE" : "MANUAL");
            telemetry.addData("AprilTag", haveTag);
            telemetry.addData("Distance", "%.3f m", dist);
            telemetry.addData("Tag range", "%.3f m", robot.aprilPos[1]);
            telemetry.addData("Tag bearing", "%.1f deg", robot.aprilPos[0]);
            telemetry.addData("Cmd RPM", "%.0f", cmdRpm);
            telemetry.addData("Manual RPM", "%.0f (step %.0f)", manualRpm, rpmStep);
            telemetry.addData("Actual RPM", "%.0f", -robot.getShooterRPM());
            telemetry.addData("READY", "rpm=%b aim=%b", rpmReady, aimReady);
            telemetry.addData("Shots logged", shotIndex);
            telemetry.update();
        }

        closeLog();
    }

    // ---------------------------------------------------------------
    private void fireSingleShot(double cmdRpm, String mode) {
        long t0 = System.currentTimeMillis();
        while (opModeIsActive() && Math.abs(robot.getShooterRPM() - cmdRpm) > 70) {
            if (System.currentTimeMillis() - t0 > RPM_SETTLE_MS) break;
            sleep(20);
        }

        double actualRpm = robot.getShooterRPM();
        double dist      = robot.finalHorizontalDist;
        String note      = (Math.abs(actualRpm - cmdRpm) <= 70) ? "ok" : "rpm_timeout";

        robot.openGate();
        sleep(GATE_OPEN_MS);
        robot.closeGate();
        sleep(50);                    // let gate close before next shot

        logShot(dist, cmdRpm, actualRpm, mode, note);
    }

    private void fireBurst(double cmdRpm, String mode) {
        for (int i = 0; i < BURST_SHOTS && opModeIsActive(); i++) {
            fireSingleShot(cmdRpm, mode);
            sleep(BURST_INTERVAL_MS);
        }
    }

    private void logMarker() {
        logShot(robot.finalHorizontalDist, 0, robot.getShooterRPM(), "marker", "distance_marker");
    }

    private void logShot(double dist, double cmdRpm, double actualRpm, String mode, String note) {
        if (logWriter == null || logClosed) return;
        shotIndex++;
        try {
            logWriter.write(String.format(
                    "%.0f,%d,%s,%.3f,%.0f,%.0f,%.0f,%.1f,%b,%.3f,%.2f,%s\n",
                    getRuntime() * 1000.0,
                    shotIndex, mode, dist, cmdRpm, actualRpm, actualRpm - cmdRpm,
                    MotorsBioBuzz.FIXED_HOOD_ANGLE_DEG,
                    robot.detectedAprilTag(), robot.aprilPos[1], robot.aprilPos[0],
                    note));
            logWriter.flush();
        } catch (IOException e) {
            telemetry.addData("LOG ERROR", e.getMessage());
        }
    }

    private void closeLog() {
        if (logWriter == null || logClosed) return;
        try { logWriter.flush(); logWriter.close(); } catch (IOException ignored) {}
        logClosed = true;
        telemetry.addData("SAVED", logFile.getAbsolutePath());
        telemetry.update();
    }
}