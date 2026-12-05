package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.teamcode.PIDFImplement;

@TeleOp
public class ShooterPIDFTune extends OpMode {
    MotorsBioBuzz motors;
    TelemetryManager telemetryM;
    PIDFImplement turretPID;

    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);

        turretPID = new PIDFImplement();
        turretPID.setConstants(0, 0, 0, 0, 0.1, 0.01);

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
    }
    int selectedConstant = 0;
    double change = 0.5;
    double setRPM = -3000;
    double shooterRPM;
    double error;
    int tuneMode;
    double currentTime;
    double lastTime;
    double deltaTime;
    double turretError;
    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
        if (gamepad1.xWasPressed()) {
            tuneMode ++;
        }
        if (tuneMode%2 == 0) {
            telemetryM.addData("Selected Constant", selectedConstant);
            if (gamepad1.dpadUpWasPressed()) {
                selectedConstant += 1;
            }
            if (gamepad1.dpadDownWasPressed()) {
                selectedConstant -= 1;
            }
            if (gamepad1.dpadRightWasPressed()) {
                if (selectedConstant % 4 == 0) {
                    motors.changeShooterPIDF(change, 0, 0, 0);
                }
                if (selectedConstant % 4 == 1) {
                    motors.changeShooterPIDF(0, change, 0, 0);
                }
                if (selectedConstant % 4 == 2) {
                    motors.changeShooterPIDF(0, 0, change, 0);
                }
                if (selectedConstant % 4 == 3) {
                    motors.changeShooterPIDF(0, 0, 0, change);
                }
            }
            if (gamepad1.dpadLeftWasPressed()) {
                if (selectedConstant % 4 == 0) {
                    motors.changeShooterPIDF(-change, 0, 0, 0);
                }
                if (selectedConstant % 4 == 1) {
                    motors.changeShooterPIDF(0, -change, 0, 0);
                }
                if (selectedConstant % 4 == 2) {
                    motors.changeShooterPIDF(0, 0, -change, 0);
                }
                if (selectedConstant % 4 == 3) {
                    motors.changeShooterPIDF(0, 0, 0, -change);
                }
            }
            if (selectedConstant % 4 == 0) {
                telemetryM.addData("Changing ", "kP");
                telemetryM.addData("kP is", motors.getShooterPIDF()[0]);
            }
            if (selectedConstant % 4 == 1) {
                telemetryM.addData("Changing ", "kI");
                telemetryM.addData("kI is", motors.getShooterPIDF()[1]);
            }
            if (selectedConstant % 4 == 2) {
                telemetryM.addData("Changing ", "kD");
                telemetryM.addData("kD is", motors.getShooterPIDF()[2]);
            }
            if (selectedConstant % 4 == 3) {
                telemetryM.addData("Changing ", "kF");
                telemetryM.addData("kF is", motors.getShooterPIDF()[3]);
            }

            if (gamepad1.leftBumperWasPressed()) {
                setRPM -= 50;
            }
            if (gamepad1.rightBumperWasPressed()) {
                setRPM += 50;
            }
            motors.runTransfer(gamepad1.left_trigger - gamepad1.right_trigger);
            motors.runShooterRPM(setRPM);
            shooterRPM = motors.getShooterRPM();
            error = setRPM - shooterRPM;
            telemetryM.addData("Error", error);
            telemetry.addData("setRPM is", setRPM);
            telemetry.addData("Shooter RPM is", shooterRPM);
        } else if (tuneMode%2 == 1) {
            motors.readTags();
            motors.runShooterRPM(0);
            //Forward
            telemetry.addData("Forward PID", "");
            turretPID.tuneConstants(gamepad2.dpadRightWasPressed(), gamepad2.dpadLeftWasPressed());
            turretPID.changeMode(gamepad2.dpadUpWasPressed(), gamepad2.dpadDownWasPressed());
            telemetry.addData("PID mode is", turretPID.getMode());
            if (turretPID.getMode() % 4 == 0) {
                telemetry.addData("KP is", turretPID.getkP());
            }
            if (turretPID.getMode() % 4 == 1) {
                telemetry.addData("KI is", turretPID.getkI());
            }
            if (turretPID.getMode() % 4 == 2) {
                telemetry.addData("KD is", turretPID.getkD());
            }
            if (turretPID.getMode() % 4 == 3) {
                telemetry.addData("KF is", turretPID.getkF());
            }

            if (motors.detectedAprilTag()) {
                turretError = motors.getRobotAprilPos()[3];
            } else {
                turretError = 0;
            }
            motors.runTurret(turretPID.PIDFOutPut(turretError, deltaTime));
            telemetry.addData("Error is", turretError);
        }
        telemetryM.update();
        telemetry.update();
    }
}
