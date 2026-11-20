package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp
public class TwoMotorShooterTest extends OpMode {
    DcMotorEx shooterMotor1;
    DcMotorEx shooterMotor2;

    @Override
    public void init() {
        shooterMotor1 = hardwareMap.get(DcMotorEx.class, "shooter");
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, "rtm");
    }
    double rpm = -4000;
    double shootVel;
    double shootVel2;
    int multiplier = 1;
    @Override
    public void loop() {


        if (gamepad1.xWasPressed()) {
            multiplier *= -1;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            rpm -= 100;
        }
        if (gamepad1.dpadRightWasPressed()) {
            rpm += 100;
        }


        shootVel = rpm * 28/60;
        shootVel2 = shootVel * multiplier;



        telemetry.addData("Shoot Velocity is", rpm);
        telemetry.addData("Shoot2 Velocity is", rpm);
        telemetry.addData("Multiplier is", multiplier);

        shooterMotor1.setVelocity(shootVel);
        shooterMotor2.setVelocity(shootVel2);

        telemetry.addData("Current rpm is", shooterMotor1.getVelocity()*28/60);
    }
}
