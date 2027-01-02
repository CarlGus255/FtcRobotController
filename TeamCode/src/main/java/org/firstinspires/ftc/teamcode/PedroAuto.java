
package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.line;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.teamcode.PIDFImplement;
import org.firstinspires.ftc.teamcode.teamcode.TimerImplement;

@Autonomous(name = "Pedro Swerve Test", group = "Test")
public class PedroAuto extends OpMode {
    TimerImplement testTimer;
    DiffySwerveDriver swerve;
    PedroDiffyDrivetrain drivetrain;
    Follower follower;
    MotorsBioBuzz motors;
    PIDFImplement pollenCenteringPID;
    TimerImplement flowerTimer;
    private final ElapsedTime moduleTimer = new ElapsedTime();

    private boolean startRequested = false;
    private boolean pathStarted = false;

    private final Pose startPose = new Pose(24, 24, Math.PI / 2);
    private final Pose pose1 = new Pose(24, 48, Math.PI);
    private final Pose pose2 = new Pose(0, 48, 0);
    Path[] autoPaths = new Path[3];
    Double[] times = {0.0, 3.0, 3.0, 3.0};
    int thisTime = 0;
    int currentPathIndex = -1;
    boolean autoFinished = false;
    Path forwardPath;
    Path leftPath;
    Path diagPath;
    private void startPath(int index) {

        currentPathIndex = index;

        follower.follow(autoPaths[currentPathIndex]);
    }

    @Override
    public void init() {
        motors = new MotorsBioBuzz();
        motors.init(hardwareMap);

        testTimer = new TimerImplement();
        flowerTimer = new TimerImplement();

        pollenCenteringPID = new PIDFImplement();
        pollenCenteringPID.setConstants(0.05, 0.05, 0.01, 0, 0.1, 0.01);

        // Initialize drivetrain hardware.
        swerve = new DiffySwerveDriver();
        swerve.initDriveOnly(hardwareMap);

        // Create Pedro drivetrain adapter.
        drivetrain = new PedroDiffyDrivetrain(
                swerve,
                1.0,
                1.0,
                6.62
        );

        // Create follower using the SAME drivetrain.
        follower = Constants.create(
                hardwareMap,
                drivetrain
        );

        // Start homing both modules.
        swerve.homeSwerves(6);

        // Forward
        forwardPath = line(startPose, pose1)
                .linear(startPose, pose1);

        // Left
        leftPath = line(pose1, pose2)
                .linear(pose1, pose2);

        // Diagonal return
        diagPath = line(pose2, startPose)
                .linear(pose2, startPose);

        autoPaths[0] =  forwardPath;
        autoPaths[1] =  leftPath;
        autoPaths[2] =  diagPath;

        moduleTimer.reset();
    }

    // Called repeatedly while the OpMode is initialized,
    // before the START button is pressed.
    @Override
    public void init_loop() {

        updateHoming();

        telemetry.addData(
                "Homing Complete",
                swerve.swervesNotHoming()
        );

        telemetry.update();
    }

    private void updateHoming() {

        double dt = moduleTimer.seconds();
        moduleTimer.reset();

        if (!Double.isFinite(dt) || dt < 0.001 || dt > 0.1) {
            dt = 0.02;
        }

        // Runs the steering and homing PID controllers.
        swerve.updateModules(dt);
    }

    @Override
    public void start() {
        startRequested = true;
        moduleTimer.reset();
    }
    boolean pathJustReached;
    boolean lastPathJustReached;
    double currentTime;
    double deltaTime;
    double lastTime;
    @Override
    public void loop() {
        currentTime = getRuntime();
        deltaTime = currentTime - lastTime;
        lastTime = currentTime;

        testTimer.setTimer(getRuntime(), times[thisTime]);
        // Wait for both modules to finish homing.
        if (!pathStarted) {

            updateHoming();

            telemetry.addData(
                    "Homing Complete",
                    swerve.swervesNotHoming()
            );

            if (startRequested && swerve.swervesNotHoming()) {

                follower.setPose(startPose);

                // Start the first path.
                startPath(0);

                pathStarted = true;
            }

            telemetry.update();
            return;
        }

        // Update Pedro every loop.
        follower.update();

        // Check whether the current path has finished.
        if (!autoFinished && !follower.isBusy()) {
            if (!lastPathJustReached) {
                pathJustReached = true;
            } else {
                pathJustReached = false;
            }

            if (pathJustReached) {
                currentTime ++;
                testTimer.resetTimer();
            }
            lastPathJustReached = true;

            if (currentPathIndex < autoPaths.length - 1) {

                // Advance to the next path.
                if (testTimer.timeMet) {
                    startPath(currentPathIndex + 1);
                    pathJustReached = false;
                    lastPathJustReached = false;
                }

            } else {

                // All paths have finished.
                autoFinished = true;
            }
        }

        // Telemetry
        DrivePowers powers = drivetrain.getLastPowers();

        telemetry.addData(
                "Path",
                (currentPathIndex + 1) + " / " + autoPaths.length
        );

        telemetry.addData("Auto Finished", autoFinished);
        telemetry.addData("Follower Mode", follower.mode());

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Forward", powers.forward());
        telemetry.addData("Strafe", powers.strafe());
        telemetry.addData("Turn", powers.turn());

        telemetry.addData(
                "Completion",
                follower.completion() * 100 + "%"
        );
        motors.update(getRuntime(), swerve.angularRate());
        telemetry.update();
    }


    @Override
    public void stop() {

        if (follower != null && pathStarted) {
            follower.stop();
        }
    }
    boolean finishedIntakeFlower;
    boolean loweringDistance;
    final double lowestBallMaxY = 0;
    double backingSpeed = 0.05;
    double fV;
    double sV;
    boolean lastFastEnough;
    boolean intakingFromFlower;
    public void intakeFlower() {
        //Confirm far away enough, lower flower, go forward till close enough, intake until last ball through, go back, flower up, continue
        motors.updateBallDetections();
        //If not far away enough -> ball x too high
        sV = pollenCenteringPID.PIDFOutPut(motors.getLargestBallX(), deltaTime);
        fV = 0;
        if (!loweringDistance && !intakingFromFlower) {
            //Check if still the case
            if (motors.getLowestBall().y < lowestBallMaxY) {
                //If not, continue with the rest of the logic
                loweringDistance = true;
                intakingFromFlower = true;
            } else {
                //Otherwise backup to have enough space
                fV = backingSpeed;
            }
        } else if (intakingFromFlower) {
            //If ball far enough to lower flower
            if (!motors.flowerDown) {
                motors.lowerFlower();
            } else {
                //After flower is lowered

                //Drive Forward until close enough; detect if the driving doesn't produce any more moving
                if (swerve.ppo.getVelX(DistanceUnit.CM) < 0.05 && swerve.ppo.getVelY(DistanceUnit.CM) < 0.05) {
                    if (!lastFastEnough) {
                        flowerTimer.resetTimer();
                    }
                    if (flowerTimer.setTimer(getRuntime(), 1)) {
                        fV = 0;
                    } else {
                        fV = 0.1;
                    }
                    lastFastEnough = true;
                } else {
                    lastFastEnough = false;
                }

                //Have the intake running
                motors.setIntakePower(1);

                //Detect if done intaking
                if (!motors.hasBalls()) {
                    intakingFromFlower = false;
                    motors.setIntakePower(0);
                    motors.liftFlower();
                }

            }
        }
        swerve.driveBot(fV, sV, 0);
    }
    //Go in, intake and drive until no more forward velocity??
}
