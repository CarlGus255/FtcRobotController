package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.teamcode.PIDFImplement;
@TeleOp
public class TuneRotationPID extends OpMode {
    DiffySwerveDriver swerve;
    PIDFImplement forwardPID;
    PIDFImplement strafePID;
    double currentTime;
    double lastTime;
    double deltaTime;
    double fV;
    double sV;
    int tuneMode = 0;
    @Override
    public void init() {
        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);
        
        forwardPID = new PIDFImplement();
        strafePID = new PIDFImplement();
        
        forwardPID.setConstants(0, 0, 0, 0, 0.1, 0.01);
        strafePID.setConstants(0, 0, 0, 0, 0.1, 0.01);
        
        swerve.leftPod.homePod(5);
        swerve.rightPod.homePod(5);
    }

    @Override
    public void init_loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
        
        swerve.updateSwerve(deltaTime);
        
        super.init_loop();
    }

    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
        
        telemetry.addData("X is", swerve.robotPos[0]);
        telemetry.addData("Y is", swerve.robotPos[1]);
        telemetry.addData("Heading is", swerve.robotPos[2]);
        
        if (gamepad1.xWasPressed()) {
            tuneMode += 1;
        }
        if (gamepad1.yWasPressed()) {
            tuneMode -= 1;
        }
        
        if (tuneMode%2 == 0) {
            //Forward
            telemetry.addData("Forward PID", "");
            forwardPID.tuneConstants(gamepad2.dpadRightWasPressed(), gamepad2.dpadLeftWasPressed());
            forwardPID.changeMode(gamepad2.dpadUpWasPressed(), gamepad2.dpadDownWasPressed());
            telemetry.addData("PID mode is", forwardPID.getMode());
            if (forwardPID.getMode() % 4 == 0) {
                telemetry.addData("KP is", forwardPID.getkP());
            }
            if (forwardPID.getMode() % 4 == 1) {
                telemetry.addData("KI is", forwardPID.getkI());
            }
            if (forwardPID.getMode() % 4 == 2) {
                telemetry.addData("KD is", forwardPID.getkD());
            }
            if (forwardPID.getMode() % 4 == 3) {
                telemetry.addData("KF is", forwardPID.getkF());
            }
        }
        if (tuneMode%2 == 1) {
            //Strafe
            telemetry.addData("strafe PID", "");
            strafePID.tuneConstants(gamepad2.dpadRightWasPressed(), gamepad2.dpadLeftWasPressed());
            strafePID.changeMode(gamepad2.dpadUpWasPressed(), gamepad2.dpadDownWasPressed());
            telemetry.addData("PID mode is", strafePID.getMode());
            if (strafePID.getMode() % 4 == 0) {
                telemetry.addData("KP is", strafePID.getkP());
            }
            if (strafePID.getMode() % 4 == 1) {
                telemetry.addData("KI is", strafePID.getkI());
            }
            if (strafePID.getMode() % 4 == 2) {
                telemetry.addData("KD is", strafePID.getkD());
            }
            if (strafePID.getMode() % 4 == 3) {
                telemetry.addData("KF is", strafePID.getkF());
            }
        }
        
        fV = forwardPID.PIDFOutPut(swerve.robotPos[1], deltaTime);
        sV = strafePID.PIDFOutPut(swerve.robotPos[0], deltaTime);
        swerve.driveBotFieldCentricDriveChangeLock(fV, sV, 0, deltaTime);
        
        swerve.updateSwerve(deltaTime);
        telemetry.update();
    }
}
