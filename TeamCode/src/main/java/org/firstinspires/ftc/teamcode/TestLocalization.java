package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@TeleOp
public class TestLocalization extends OpMode {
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
        //Optional hive-field offset vector reset?
        super.init_loop();
    }
    double currentTime;
    double lastTime;
    double deltaTime;
    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
        motors.updateCameraLocalization();
        motors.update(getRuntime(), swerve.angularRate());

        telemetry.addData("Transfer Power", motors.transferPower);
        telemetry.addData("Intaking", motors.intaking);
        telemetry.addData("lTransfer Power", motors.transferMotorLeft.getPower());
        telemetry.addData("rTransfer Power", motors.transferMotorRight.getPower());
        telemetry.addData("Delta time is", deltaTime);
        telemetry.addData("------- Localization Vector -------", "");
        telemetry.addData("Camera localized X is", motors.getLocalizationVector()[0]);
        telemetry.addData("Camera localized Y is", motors.getLocalizationVector()[1]);
        telemetry.addData("Camera localized Z is", motors.getLocalizationVector()[2]);
        telemetry.addData("------- April Vector -------", "");
        telemetry.addData("Camera april X is", motors.getAprilVector()[0]);
        telemetry.addData("Camera april Y is", motors.getAprilVector()[1]);
        telemetry.addData("Camera april Z is", motors.getAprilVector()[2]);
        telemetry.addData("------- Converted Camera Position Vector -------", "");
        telemetry.addData("Turret Angle is", motors.absoluteTurretAngle);
        telemetry.addData("Camera april X is", motors.getConvertedCameraPosVector()[0]);
        telemetry.addData("Camera april Y is", motors.getConvertedCameraPosVector()[1]);
        telemetry.addData("Camera april Z is", motors.getConvertedCameraPosVector()[2]);

        telemetry.update();
    }
}
