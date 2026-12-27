package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.teamcode.TimerImplement;

@TeleOp
public class TwoMotorShooterTest extends OpMode {
    DcMotorEx shooterMotor1;
    DcMotorEx shooterMotor2;
    PIDFCoefficients shooter1PIDF;
    PIDFCoefficients shooter2PIDF;
    TimerImplement timer;

    @Override
    public void init() {
        shooterMotor1 = hardwareMap.get(DcMotorEx.class, "fly1");
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, "fly2");

        shooterMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor2.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter1PIDF = new PIDFCoefficients(30, 0, 0, 2);
        shooter2PIDF = new PIDFCoefficients(30, 0, 0, 2);
        shooterMotor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooter1PIDF);
        shooterMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooter2PIDF);
    }

    double rpm = -1800;
    double shootVel;
    double shootVel2;
    int multiplier = 1;
    boolean useVelocity;
    double shootPower;
    boolean useOneVelocity;
    boolean shooting;
    double lowestVelocity;
    double currentTime = 0;
    @Override
    public void loop() {
        timer.setTimer(currentTime, 2);
        currentTime = getRuntime();


        if (gamepad1.xWasPressed()) {
            multiplier *= -1;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            rpm -= 100;
        }
        if (gamepad1.dpadRightWasPressed()) {
            rpm += 100;
        }
        if (gamepad1.dpadUpWasPressed()) {
            useVelocity = !useVelocity;
        }
        if (gamepad1.dpadDownWasPressed()) {
            useOneVelocity = !useOneVelocity;
        }
        if (gamepad1.yWasPressed()) {
            shooting = true;
            timer.resetTimer();
            lowestVelocity = Math.abs(shooterMotor1.getVelocity()*60/28);
        }
        if (shooting) {
            if (timer.timeMet) {
                shooting = false;
            }
            if (Math.abs(shooterMotor1.getVelocity()*60/28) < lowestVelocity) {
                lowestVelocity = Math.abs(shooterMotor1.getVelocity()*60/28);
            }
        }
        telemetry.addData("Lowest absolute velocity is", lowestVelocity);
        if (useVelocity) {
            shooterMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooterMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shootVel = rpm * 28 / 60;
            shootVel2 = shootVel * multiplier;

            telemetry.addData("Shoot Velocity is", rpm);
            telemetry.addData("Shoot2 Velocity is", rpm);
            telemetry.addData("Multiplier is", multiplier);
            if (!useOneVelocity) {
              shooterMotor1.setVelocity(shootVel);
              shooterMotor2.setVelocity(shootVel2);
              telemetry.addData("Using Two Velocities", "");
            } else {
                 shooterMotor1.setVelocity(shootVel);
                 shooterMotor2.setPower(shooterMotor1.getPower());
                 telemetry.addData("Using One Velocity", "");
            }

          } else {
            shooterMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shootPower = -gamepad1.left_stick_y;

            telemetry.addData("Shoot Power is", shootPower);
            shooterMotor1.setPower(shootPower);
            shooterMotor2.setPower(shootPower);
        }

        telemetry.addData("Current rpm is", shooterMotor1.getVelocity()*60/28);
        telemetry.addData("Current rpm 2 is", shooterMotor2.getVelocity()*60/28);
    }
}
