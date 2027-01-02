package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class TestConfiguration extends OpMode {
    MotorsBioBuzz motors;
    BioBuzzDiffySwerve swerve;
    @Override
    public void init() {
        swerve = new BioBuzzDiffySwerve(hardwareMap);

        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);

    }
    int mode = 0;
    double motorPower;
    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) {
            mode ++;
        }
        if (gamepad1.dpadDownWasPressed()) {
            mode --;
        }

        motorPower = gamepad1.left_stick_y;
        telemetry.addData("Motor Power is", motorPower);

        if (mode%8 == 0) {
            telemetry.addData("This is ltm", "");
            telemetry.addData("Encoder is", swerve.ltm.getCurrentPosition());
            swerve.ltm.setPower(motorPower);
            telemetry.addData("Motor is set to", swerve.ltm.getPower());
        }
        if (mode%8 == 1) {
            telemetry.addData("This is lbm", "");
            telemetry.addData("Encoder is", swerve.lbm.getCurrentPosition());
            swerve.lbm.setPower(motorPower);
            telemetry.addData("Motor is set to", swerve.lbm.getPower());
        }
        if (mode%8 == 2) {
            telemetry.addData("This is rtm", "");
            telemetry.addData("Encoder is", swerve.rtm.getCurrentPosition());
            swerve.rtm.setPower(motorPower);
            telemetry.addData("Motor is set to", swerve.rtm.getPower());
        }
        if (mode%8 == 3) {
            telemetry.addData("This is rbm", "");
            telemetry.addData("Encoder is", swerve.rbm.getCurrentPosition());
            swerve.rbm.setPower(motorPower);
            telemetry.addData("Motor is set to", swerve.rbm.getPower());
        }
        if (mode%8 == 4) {
            telemetry.addData("This is left shooter", "");
            telemetry.addData("Encoder is", motors.lShoot.getCurrentPosition());
            motors.lShoot.setPower(motorPower);
        }
        if (mode%8 == 5) {
            telemetry.addData("This is Right Shooter", "");
            telemetry.addData("Encoder is", motors.rShoot.getCurrentPosition());
            motors.rShoot.setPower(motorPower);
        }
        if (mode%8 == 6) {
            telemetry.addData("This is Transfer", "");
            telemetry.addData("Encoder is", motors.transfer.getCurrentPosition());
            motors.transfer.setPower(motorPower);
        }

        if (mode%8 == 7) {
            telemetry.addData("This is intake", "");
            telemetry.addData("Encoder is", motors.intake.getCurrentPosition());
            motors.intake.setPower(motorPower);
        }
    }
}
