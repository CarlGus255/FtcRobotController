package org.firstinspires.ftc.teamcode;

import static java.lang.Double.NaN;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class TestSwerve extends OpMode {
    DiffySwerveDriver swerve;
    @Override
    public void init() {
        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);
    }
    int podNum;
    DiffySwervePod chosenPod;
    double angle;
    double magnitude;
    double currentTime;
    double lastTime;
    double deltaTime;
    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
        angle = Math.atan(-gamepad1.left_stick_y/gamepad1.left_stick_x) * 360/6.28;
        if (Double.isNaN(angle)) {
            angle = 0;
        }
        magnitude = Math.hypot(-gamepad1.left_stick_y, gamepad1.left_stick_x);
        if (Double.isNaN(magnitude)) {
            magnitude = 0;
        }
        if (gamepad1.rightTriggerWasPressed()) {
            podNum++;
        }
        if (gamepad1.leftTriggerWasPressed()) {
            podNum--;
        }
        if (podNum %2 == 0) {
            chosenPod = swerve.leftPod;
            telemetry.addData("Left Pod", "");
        } else if (podNum %2 == 1) {
            chosenPod = swerve.rightPod;
            telemetry.addData("Right Pod", "");
        }
        if(gamepad1.yWasPressed()) {
            chosenPod.homePod(6);
        }
        telemetry.addData("----- Motor Info -----", "");
        telemetry.addData("top motor power is", chosenPod.topMotor.getPower());
        telemetry.addData("top motor speed is", chosenPod.topMotor.getVelocity());
        telemetry.addData("top motor encoder is", chosenPod.topMotor.getCurrentPosition());
        telemetry.addData("bottom motor power is", chosenPod.bottomMotor.getPower());
        telemetry.addData("bottom motor speed is", chosenPod.bottomMotor.getVelocity());
        telemetry.addData("bottom motor encoder is", chosenPod.bottomMotor.getCurrentPosition());

        telemetry.addData("----- Low Level Info -----", "");
        telemetry.addData("Translation is", chosenPod.translation);
        telemetry.addData("Rotation is", chosenPod.rotation);
        telemetry.addData("Angle is", angle);
        telemetry.addData("Magnitude is", magnitude);


        if (chosenPod.homing) {
            telemetry.addData("----- Homing Info -----", "");
            telemetry.addData("We are homing", "");
            telemetry.addData("Homing Error is", chosenPod.homingError);
            telemetry.addData("Homing count is", chosenPod.homingCount);
        } else {
            chosenPod.vectorPod(angle, magnitude);

        }
        telemetry.addData("Heading Error is", chosenPod.headingError);

        swerve.updateSwerve(deltaTime);
    }
}
