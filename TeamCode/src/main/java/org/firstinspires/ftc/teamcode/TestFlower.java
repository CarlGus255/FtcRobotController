package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class TestFlower extends OpMode {
    DiffySwerveDriver swerve;
    MotorsBioBuzz motors;

    @Override
    public void init() {
        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);

        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);

        swerve.leftPod.homePod(6);
        swerve.rightPod.homePod(6);
    }

    double flowerPos = 0;
    boolean centeringPollen;
    double centeringTune = 0;
    double currentTime;
    double lastTime;
    double deltaTime;
    boolean flowerDown;
    boolean flowerUp;
    boolean manualChange;
    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
        if (gamepad1.dpadLeftWasPressed()) {
            flowerPos -= 0.03;
            manualChange = true;
        }
        if (gamepad1.dpadRightWasPressed()) {
            flowerPos += 0.03;
            manualChange = true;
        }
        telemetry.addData("Set Flower Pos is", flowerPos);
        if(gamepad1.dpadUpWasPressed()) {
            centeringPollen = !centeringPollen;
        }
        if (gamepad1.leftBumperWasPressed()) {
            centeringTune -= 0.01;
        }
        if (gamepad1.rightBumperWasPressed()) {
            centeringTune += 0.01;
        }
        telemetry.addData("Centering on Pollen", centeringPollen);
        telemetry.addData("Centering Pollen Tune Value", centeringTune);
        if (centeringPollen) {
            swerve.driveBot(-gamepad1.left_stick_y, -motors.getLargestBallX()*centeringTune, gamepad1.right_stick_x);
        }
        motors.runIntake(gamepad1.right_trigger-gamepad1.left_trigger);
        telemetry.addData("Error is", motors.getLargestBallX());
        telemetry.addData("TY is", motors.getLargestBallY());
        //Toggles
        if (gamepad1.aWasPressed()) {
            motors.lowerFlower();
            manualChange = false;
        }
        if (gamepad1.xWasPressed()) {
            motors.liftFlower();
            manualChange = false;
        }
        if (gamepad1.yWasPressed()) {
            motors.toggleFlower();
            manualChange = false;
        }
        //Checks
        if (motors.flowerIntake.getPosition() == motors.flowerUpPos) {
            flowerUp = true;
        } else {
            flowerUp = false;
        }
        if (motors.flowerIntake.getPosition() == motors.flowerDownPos) {
            flowerDown = true;
        } else {
            flowerDown = false;
        }
        //Prints
        if (flowerDown) {
            telemetry.addData("Flower is down", "");
        }
        if (flowerUp) {
            telemetry.addData("Flower is up", "");
        }
        //Write
        if (manualChange) {
            motors.flowerIntake.setPosition(flowerPos);
        }
        telemetry.addData("Current Flower Pos is", motors.flowerIntake.getPosition());
        swerve.updateSwerve(deltaTime);
        motors.update(getRuntime(), swerve.angularRate());

    }
}
