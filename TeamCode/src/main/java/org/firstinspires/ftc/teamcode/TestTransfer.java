package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
@TeleOp
public class TestTransfer extends OpMode {
    MotorsBioBuzz motors;
    DiffySwerveDriver swerve;
    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);

        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);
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
    double transferPower;
    boolean powerTransfer;
    @Override
    public void loop() {
        transferPower = gamepad1.left_trigger - gamepad1.right_trigger;
        telemetry.addData("Transfer Power Is", transferPower);

        if (gamepad1.xWasPressed()) {
            powerTransfer = !powerTransfer;
        }
        telemetry.addData("We are using motors.powerTransfer ", powerTransfer);

        if (!powerTransfer) {
            motors.transferMotorLeft.setPower(transferPower);
            motors.transferMotorRight.setPower(transferPower);
        } else {
            motors.powerTransfer(transferPower);
            motors.update(getRuntime(), swerve.angularRate());
        }
    }
}
