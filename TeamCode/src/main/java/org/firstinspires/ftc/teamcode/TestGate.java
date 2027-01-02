package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class TestGate extends OpMode {
    MotorsBioBuzz motors;
    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);
        motors.closeGate();
    }
    double manualGatePos;
    boolean manualGate;
    @Override
    public void loop() {
        //Manual Gate Toggles
        if (gamepad1.aWasPressed()) {
            motors.closeGate();
            manualGate = false;
        }
        if (gamepad1.xWasPressed()) {
            motors.openGate();
            manualGate = false;
        }
        if (gamepad1.yWasPressed()) {
            motors.toggleGate();
            manualGate = false;
        }
        if (gamepad1.bWasPressed()) {
            motors.setGateShootPos();
            manualGate = false;
        }
        //Manual gate incrementing
        if (gamepad1.dpadLeftWasPressed()) {
            manualGatePos -= 0.02;
            manualGate = true;
        }
        if (gamepad1.dpadRightWasPressed()) {
            manualGatePos += 0.02;
            manualGate = true;
        }
        telemetry.addData("Manual Gate Control", manualGate);
        if (manualGate) {
            motors.gate.setPosition(manualGatePos);
        }
        telemetry.addData("Manual set position", manualGatePos);
        telemetry.addData("Gate set position", motors.gate.getPosition());
        //Intaking automation
        motors.runIntake(gamepad1.left_trigger-gamepad1.right_trigger);
        telemetry.addData("Motors intaking", motors.intaking);
        telemetry.addData("Motors shoot", motors.shoot);
        telemetry.addData("Motors over possession", motors.overPossession);
        //Launching automation

        motors.update(getRuntime(), 0);
    }
}
