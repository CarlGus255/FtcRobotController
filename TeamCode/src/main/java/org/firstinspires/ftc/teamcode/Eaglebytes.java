package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDCoefficients;

@TeleOp
public class Eaglebytes extends OpMode {
    DcMotorEx flm;
    DcMotorEx frm;
    DcMotorEx blm;
    DcMotorEx brm;
    DcMotorEx intake;
    CRServo lIntakeServo;
    CRServo rIntakeServo;
    CRServo windMill;
    DcMotorEx flyWheel;
    //Limelight3A ll;
    double LYinput;
    double rotate;
    double LXinput;
    double speedMod = 1.0;
    double tx;
    double ty;
    double ta;
    boolean autoDrive = true;
    //LLResult llResult;
    double scale = 0.3;
    double intakePower;
    double launchVel;
    double windMillPower = 0;
    int focusMotor;

    @Override
    public void init() {
        flm = hardwareMap.get(DcMotorEx.class, "flm");
        frm= hardwareMap.get(DcMotorEx.class, "frm");
        blm = hardwareMap.get(DcMotorEx.class, "blm");
        brm= hardwareMap.get(DcMotorEx.class, "brm");
        flyWheel = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        lIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
        rIntakeServo = hardwareMap.get(CRServo.class,"rightIntakeServo");
        windMill = hardwareMap.get(CRServo.class, "windMillServo");
        //ll = hardwareMap.get(Limelight3A.class, "limeLight");
        //ll.start();
        //ll.pipelineSwitch(0);
        flm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        brm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        blm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frm.setDirection(DcMotorSimple.Direction.FORWARD);
        brm.setDirection(DcMotorSimple.Direction.FORWARD);
        flm.setDirection(DcMotorSimple.Direction.REVERSE);
        blm.setDirection(DcMotorSimple.Direction.REVERSE);

        windMill.setDirection(DcMotorSimple.Direction.REVERSE);
        rIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        flyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


    }
    double shooterRPM= 3500;

    @Override
    public void loop() {
        // gamepad1.right_stick_y - input from right joystick
        // gamepad1.left_stick_y - input from left joystick

        // gamepad1.dpadUpWasPressed() - True when dpad up was pressed once
        // gamepad1.dpadDownWasPressed() - True when dpad down was pressed once

        /*
        llResult = ll.getLatestResult();
        tx = llResult.getTx();
        ty = llResult.getTy();
        ta = llResult.getTa();
         */
        /*
        if (gamepad1.xWasPressed()) {
            autoDrive = !autoDrive;
        }
        */
        LYinput = (gamepad1.left_stick_y);
        LXinput = (gamepad1.left_stick_x);
        rotate = (gamepad1.right_stick_x);
        intakePower = (gamepad1.right_trigger-gamepad1.left_trigger);

        intake.setPower(intakePower);
        rIntakeServo.setPower(intakePower);
        lIntakeServo.setPower(intakePower);

        if (gamepad1.dpadUpWasPressed()) {
            shooterRPM += 100;
        }

        if (gamepad1.dpadDownWasPressed()) {
            shooterRPM =- 100;
        }

        launchVel = shooterRPM * 60/28;
        if (gamepad1.right_bumper) {
            flyWheel.setVelocity(launchVel);

        }
        else {
            flyWheel.setVelocity(0);

        }

        if (gamepad1.left_bumper ) {
            windMillPower = 1;
        }
        else {
            windMillPower = 0;
        }


        /*
        if (autoDrive) {

            if (tx < -10) {
                rotate = -scale * Math.abs(tx) / 10;
            }
            if (tx > 10){
                rotate = scale * Math.abs(tx) / 10;
            }


            /*
            if (tx >= 5 || tx <= -5) {
                rotate = tx * scale;
            }

        }
        */


        if (gamepad1.dpadLeftWasPressed()) {
            speedMod += 0.01;
        }

        if (gamepad1.dpadRightWasPressed()) {
            speedMod -= 0.01;
        }

        flPower = (LYinput - LXinput - rotate) * speedMod;
        blPower = (LYinput + LXinput - rotate) * speedMod;
        frPower = -(LYinput + LXinput + rotate) * speedMod;
        brPower =  -(LYinput - LXinput + rotate) * speedMod;

        flm.setPower(flPower);
        blm.setPower(blPower);
        frm.setPower(frPower);
        brm.setPower(brPower);

        telemetry.addData("flPower", flPower);
        telemetry.addData("blPower", blPower);
        telemetry.addData("frPower", frPower);
        telemetry.addData("brPower", brPower);


        windMill.setPower(windMillPower);



        telemetry.addData("scale", scale);
        telemetry.addData("flyWheelVelocity",flyWheel.getVelocity());

        //Debugging Drive Directions
        if (gamepad2.xWasPressed()) {
            focusMotor -= 1;
        }
        if (gamepad2.yWasPressed()) {
            focusMotor +=1;
        }
        if (focusMotor%4 == 0) {
            if (gamepad2.leftBumperWasPressed()) {
                if (flm.getDirection() == DcMotorSimple.Direction.FORWARD) {
                    flm.setDirection(DcMotorSimple.Direction.REVERSE);
                } else {
                    flm.setDirection(DcMotorSimple.Direction.FORWARD);
                }

            }
            telemetry.addData("We are on " + "FLM" + ", run mode is, ", flm.getDirection());
        }
        if (focusMotor%4 == 1) {
            if (gamepad2.leftBumperWasPressed()) {
                if (frm.getDirection() == DcMotorSimple.Direction.FORWARD) {
                    frm.setDirection(DcMotorSimple.Direction.REVERSE);
                } else {
                    frm.setDirection(DcMotorSimple.Direction.FORWARD);
                }

            }
            telemetry.addData("We are on " + "FRM" + ", run mode is, ", frm.getDirection());
        }
        if (focusMotor%4 == 2) {
            if (gamepad2.leftBumperWasPressed()) {
                if (blm.getDirection() == DcMotorSimple.Direction.FORWARD) {
                    blm.setDirection(DcMotorSimple.Direction.REVERSE);
                } else {
                    blm.setDirection(DcMotorSimple.Direction.FORWARD);
                }

            }
            telemetry.addData("We are on " + "BLM" + ", run mode is, ", blm.getDirection());
        }
        if (focusMotor%4 == 3) {
            if (gamepad2.leftBumperWasPressed()) {
                if (brm.getDirection() == DcMotorSimple.Direction.FORWARD) {
                    brm.setDirection(DcMotorSimple.Direction.REVERSE);
                } else {
                    brm.setDirection(DcMotorSimple.Direction.FORWARD);
                }

            }
            telemetry.addData("We are on " + "BRM" + ", run mode is, ", brm.getDirection());
        }
    }
    double flPower;
    double blPower;
    double frPower;
    double brPower;

}