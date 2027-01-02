package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.teamcode.TimerImplement;

@Autonomous(name = "AutoBioBuzzClean", group = "Autonomous")
public class AutoBioBuzzClean extends OpMode {

    // ----- Subsystems -----
    private MotorsBioBuzz motors;
    private DiffySwerveDriver swerve;

    // ----- Timers -----
    private final TimerImplement shootTimer = new TimerImplement();
    private final TimerImplement driveTimer = new TimerImplement();

    // ----- Loop timing -----
    private double lastTime;
    private double deltaTime;

    // ----- Tunables -----
    private static final double SHOOT_RPM        = -4900;   // same as original
    private static final double SPINUP_S         = 1.5;     // wait before feeding
    private static final double SHOOT_DURATION_S = 5.0;     // total shoot phase
    private static final double DRIVE_DURATION_S = 3.0;     // forward drive
    private static final double DRIVE_POWER      = 1.0;     // tune if too fast
    private static final double HOOD_ANGLE_DEG   = 62.0;    // matches original loop()
    /** Flip to -1.0 if balls feed backwards. */
    private static final double TRANSFER_DIRECTION = 1.0;
    double shooterError;

    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);
        motors.isTransfer = false;                 // don't feed until we ask
        motors.transferPower = TRANSFER_DIRECTION;
        motors.setHoodAngle(HOOD_ANGLE_DEG);

        swerve = new DiffySwerveDriver();
        swerve.init(hardwareMap);
        swerve.leftPod.homePod(5);
        swerve.rightPod.homePod(5);

        lastTime = getRuntime();
    }

    @Override
    public void init_loop() {
        tick();
        swerve.updateSwerve(deltaTime);

        if (gamepad1.xWasPressed()) {
            motors.blueTeam = !motors.blueTeam;
        }
        telemetry.addData("Alliance", motors.blueTeam ? "Blue" : "Red");
        telemetry.update();
    }

    @Override
    public void start() {
        shootTimer.resetTimer();
        driveTimer.resetTimer();
        lastTime = getRuntime();
    }

    @Override
    public void loop() {
        shooterError = Math.abs(motors.getShooterRPM() - SHOOT_RPM);
        tick();
        swerve.updateSwerve(deltaTime);

        // Refresh subsystem state
        motors.updateDeltaTime(deltaTime);
        motors.aimTurret();
        motors.update(getRuntime(), swerve.angularRate());
        motors.setHoodAngle(HOOD_ANGLE_DEG);

        shootTimer.setTimer(getRuntime(), SHOOT_DURATION_S);

        if (!shootTimer.timeMet) {
            runShootPhase();
        } else {
            runDrivePhase();
        }

        updateTelemetry();
    }

    /** Spin up the shooter, then feed once it's had time to reach speed. */
    private void runShootPhase() {
        motors.runShooterRPM(SHOOT_RPM);
        motors.openGate();

        if (shootTimer.getDuration() < SPINUP_S) {
            // Hold transfer while the flywheel spins up.
            motors.isTransfer = false;
        } else {
            // updateTransfer() will apply transferPower (== TRANSFER_DIRECTION).
            motors.isTransfer = true;
        }
    }

    /** Stop the shooter and drive forward for a fixed duration, then hold. */
    private void runDrivePhase() {
        motors.runShooterRPM(0);
        motors.isTransfer = false;
        motors.closeGate();

        driveTimer.setTimer(getRuntime(), DRIVE_DURATION_S);
        if (!driveTimer.timeMet) {
            swerve.driveBot(DRIVE_POWER, 0, 0);
        } else {
            swerve.driveBotFieldCentricDriveChangeLock(0, 0, 0, deltaTime);
        }
    }

    private void tick() {
        double now = getRuntime();
        deltaTime = now - lastTime;
        lastTime = now;
    }

    private void updateTelemetry() {
        telemetry.addData("Alliance",         motors.blueTeam ? "Blue" : "Red");
        telemetry.addData("Phase",            shootTimer.timeMet ? "Drive" : "Shoot");
        telemetry.addData("Shoot Duration",   shootTimer.getDuration());
        telemetry.addData("Shooter RPM",      motors.getShooterRPM());
        telemetry.addData("Target RPM",       SHOOT_RPM);
        telemetry.addData("Hood Angle",       HOOD_ANGLE_DEG);
        telemetry.addData("Robot X",          swerve.robotPos[0]);
        telemetry.addData("Robot Y",          swerve.robotPos[1]);
        telemetry.addData("Robot Heading",    swerve.robotPos[2]);
        telemetry.addData("Delta Time",       deltaTime);
        telemetry.update();
    }
}