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
    DiffySwerveDriver swerve;

    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);

        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        motors.intaking = false;
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            motors.blueTeam = !motors.blueTeam;
        }
        if (motors.blueTeam) {
            telemetry.addData("We are: ", "Blue Team");
        } else {
            telemetry.addData("We are: ", "Red Team");
        }
        super.init_loop();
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
    boolean findRange;
    @Override
    public void loop() {
        currentTime = getRuntime();
        motors.updateDeltaTime(currentTime);   // ADD
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
        if (gamepad1.xWasPressed()) {
            tuneMode ++;
        }
        if (tuneMode%3 == 0) {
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
        } else if (tuneMode%3 == 1) {
            motors.runTransfer(0);
            motors.readTags();
            motors.runShooterRPM(0);
            //Forward
            telemetry.addData("Forward PID", "");
            motors.turretPID.tuneConstants(gamepad2.dpadRightWasPressed(), gamepad2.dpadLeftWasPressed());
            motors.turretPID.changeMode(gamepad2.dpadUpWasPressed(), gamepad2.dpadDownWasPressed());
            telemetry.addData("PID mode is", motors.turretPID.getMode());
            if (motors.turretPID.getMode() % 4 == 0) {
                telemetry.addData("KP is", motors.turretPID.getkP());
            }
            if (motors.turretPID.getMode() % 4 == 1) {
                telemetry.addData("KI is", motors.turretPID.getkI());
            }
            if (motors.turretPID.getMode() % 4 == 2) {
                telemetry.addData("KD is", motors.turretPID.getkD());
            }
            if (motors.turretPID.getMode() % 4 == 3) {
                telemetry.addData("KF is", motors.turretPID.getkF());
            }

            //motors.runTurret(motors.turretPID.PIDFOutPut(turretError, deltaTime));
            telemetry.addData("Error is", motors.turretError);

            if (gamepad1.dpadUpWasPressed()) {
                motors.useTurretFeedForward = !motors.useTurretFeedForward;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                motors.feedForwardConstant -= 0.0005;
            }
            if (gamepad1.dpadRightWasPressed()) {
                motors.feedForwardConstant += 0.0005;
            }
            telemetry.addData("Using FeedForward Constant", motors.useTurretFeedForward);
            telemetry.addData("FeedForward Constant Is", motors.feedForwardConstant);
            //telemetry.addData("Angular Rate is", motors.swerve.angularRate());
            telemetry.addData("Feed Forward is", motors.ff);
        } else if (tuneMode%3 == 2) {
            if (gamepad1.yWasPressed()) {
                findRange = !findRange;
            }
            if (gamepad1.aWasPressed()) {
                motors.toggleFindMid();
            }
            if (gamepad1.dpadLeftWasPressed()) {
                motors.findPower -= 0.01;
            }
            if (gamepad1.dpadRightWasPressed()) {
                motors.findPower += 0.01;
            }
            telemetry.addData("Find Power is", motors.findPower);
            telemetry.addData("We are finding range", findRange);
            telemetry.addData("We are finding mid", motors.findMid);
            motors.findValueRange(findRange);

            telemetry.addData("Analog Min", motors.analogMin);
            telemetry.addData("Analog Max", motors.analogMax);

            telemetry.addData("Analog Mid is", motors.analogMid);
            telemetry.addData("Current analo is", motors.turretAnalog.getVoltage());

            telemetry.addData("Turret Error is", motors.turretError);
        }
        motors.update(getRuntime(), swerve.angularRate());
        telemetryM.update();
        telemetry.update();
    }
}
