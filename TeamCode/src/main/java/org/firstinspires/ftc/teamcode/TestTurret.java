package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
@TeleOp
public class TestTurret extends OpMode {
    MotorsBioBuzz motors;
    DiffySwerveDriver swerve;
    RangeFinder leftRange;
    RangeFinder rightRange;

    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);

        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);

        leftRange = new RangeFinder();
        rightRange = new RangeFinder();

    }
    double currentTime;
    double deltaTime;
    double lastTime;
    double lAnalog;
    double rAnalog;
    int focus = 0;
    CRServo focusedServo;
    AnalogInput focusedAnalog;
    RangeFinder focusedRange;
    boolean run;
    boolean findMid;
    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;
        if (gamepad1.rightTriggerWasPressed()) {
            focus ++;
        }
        if (gamepad1.leftTriggerWasPressed()) {
            focus --;
        }
        if (focus %2 == 0) {
            focusedServo = motors.lTurret;
            focusedAnalog = motors.lTurretAnalog;
            focusedRange = leftRange;
        }
        if (focus %2 == 1) {
            focusedServo = motors.rTurret;
            focusedAnalog = motors.rTurretAnalog;
            focusedRange = rightRange;
        }
        telemetry.addData("Focused Servo is", focusedServo);
        telemetry.addData("Focused Analog is", focusedAnalog);
        telemetry.addData("Focused Range is", focusedRange);
        if (gamepad1.xWasPressed()) {
            run = !run;
        }
        if (gamepad1.aWasPressed()) {
            findMid = !findMid;
        }
        telemetry.addData("Run is", run);
        telemetry.addData("findMid is", findMid);
        motors.findValueRange(run, findMid, focusedAnalog, focusedServo, focusedRange);
        telemetry.addData("----- Results -----", "");
        telemetry.addData("Analog min is", focusedRange.analogMin);
        telemetry.addData("Analog max is", focusedRange.analogMax);
        telemetry.addData("Analog mid is", focusedRange.analogMid);
        telemetry.addData("Command power is", focusedServo.getPower());
        telemetry.addData("Current Analog is", focusedAnalog.getVoltage());

        if (gamepad2.xWasPressed()) {
            motors.runTurretMiddle();
        }
        if (motors.runMid) {
            telemetry.addData("Running to mid on both", "");
            telemetry.addData("Left servo deg error is", motors.lErrorDeg);
            telemetry.addData("Right servo deg error is", motors.rErrorDeg);
        }
        if (gamepad2.yWasPressed()) {
            motors.zeroTurretPot();
        }
        if (gamepad2.dpadLeftWasPressed()) {
            motors.backlashOffsetDeg -= 1;
        }
        if (gamepad2.dpadRightWasPressed()) {
            motors.backlashOffsetDeg += 1;
        }
        telemetry.addData("Backlash offset is", motors.backlashOffsetDeg);
        if (gamepad2.bWasPressed()) {
            motors.offsetBacklash = !motors.offsetBacklash;
        }
        telemetry.addData("Offset backlash", motors.offsetBacklash);

        if (motors.offsetBacklash) {
            motors.runOffsetTurret(gamepad2.left_stick_x);
        }
        motors.followerTurretServoPID.tuneConstants(gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed());
        motors.followerTurretServoPID.changeMode(gamepad1.dpadUpWasPressed(), gamepad1.dpadDownWasPressed());
        telemetry.addData("PID mode is", motors.followerTurretServoPID.getMode());
        if (motors.followerTurretServoPID.getMode() % 4 == 0) {
            telemetry.addData("KP is", motors.followerTurretServoPID.getkP());
        }
        if (motors.followerTurretServoPID.getMode() % 4 == 1) {
            telemetry.addData("KI is", motors.followerTurretServoPID.getkI());
        }
        if (motors.followerTurretServoPID.getMode() % 4 == 2) {
            telemetry.addData("KD is", motors.followerTurretServoPID.getkD());
        }
        if (motors.followerTurretServoPID.getMode() % 4 == 3) {
            telemetry.addData("KF is", motors.followerTurretServoPID.getkF());
        }

        telemetry.addData("Left deg is", motors.getLeftTurretPotDeg());
        telemetry.addData("Right deg is", motors.getRightTurretPotDeg());
        telemetry.addData("Backlash error is", motors.backlashOffsetError);
        telemetry.addData("Backlash Difference is", motors.backlashDifference);
        telemetry.addData("Left Velocity is", motors.lAnalogData.getLatestVelocity());
        telemetry.addData("Right Velocity is", motors.rAnalogData.getLatestVelocity());

        swerve.updateSwerve(deltaTime);
        if (!run && !findMid) {
            motors.update(currentTime, swerve.angularRate());
        }
    }
}
