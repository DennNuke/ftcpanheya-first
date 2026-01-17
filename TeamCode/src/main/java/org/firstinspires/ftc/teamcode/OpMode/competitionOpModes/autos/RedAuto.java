package org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.autos; // make sure this aligns with class location

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import  com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.config.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.config.subsystems.ShooterController;

@Disabled
@Autonomous(name = "RED Auto", group = "Examples")
public class RedAuto extends OpMode {

    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    ShooterController shooter;
    IntakeController intake;

    private int pathState;
    private final Pose startPose = new Pose(63.80576631259484, 8.303490136570568, Math.toRadians(90)); // Start Pose of our robot.
    private final Pose scorePose = new Pose(65.55386949924127, 40, Math.toRadians(55)); // Scoring Pose of our robot. It is facing the goal at a 135 degree angle.
    private final Pose scorePose2 = new Pose(65.55386949924127, 24.691957511380885, Math.toRadians(55)); // Scoring Pose of our robot. It is facing the goal at a 135 degree angle.
    private final Pose parkPose = new Pose(90, 40, Math.toRadians(125)); // Scoring Pose of our robot. It is facing the goal at a 135 degree angle.
    private Path scorePreload,scorePreload2,scorePreload3;
    private PathChain shootPose;

    public void buildPaths() {
        /* This is our scorePreload path. We are using a BezierLine, which is a straight line. */
        scorePreload = new Path(new BezierLine(startPose, scorePose));
        scorePreload.setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading());
        scorePreload2 = new Path(new BezierLine(scorePose,scorePose2));
        scorePreload2.setLinearHeadingInterpolation(scorePose.getHeading(),scorePose2.getHeading());
        scorePreload3 = new Path(new BezierLine(scorePose2,parkPose));
        scorePreload3.setConstantHeadingInterpolation(scorePose2.getHeading());
    /* Here is an example for Constant Interpolation
    scorePreload.setConstantInterpolation(startPose.getHeading()); */

        /* This is our grabPickup1 PathChain. We are using a single path with a BezierLine, which is a straight line. */

    }
    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                follower.followPath(scorePreload);
                setPathState(1);
                break;
            case 1:
                if(!follower.isBusy()){
                    follower.followPath(scorePreload2);
                    setPathState(2);
                }
            case 2:
                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the scorePose's position */
                if(!follower.isBusy() && !shooter.isBusy()) {

                    intake.intake();
                    /* Set the state to a Case we won't use or define, so it just stops running an new paths */
                    if(pathTimer.getElapsedTimeSeconds() > 10)
                        setPathState(3);
                }
                break;
            case 3:
                if(!follower.isBusy()){
                    follower.followPath(scorePreload3);
                    setPathState(-1);
                    intake.stop();
                    shooter.stop();
                }
                break;
        }
    }

    /** These change the states of the paths and actions. It will also reset the timers of the individual switches **/
    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }
    /** This is the main loop of the OpMode, it will run repeatedly after clicking "Play". **/
    @Override
    public void loop() {

        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        shooter.update();
        intake.update();
        autonomousPathUpdate();

        // Feedback to Driver Hub for debugging
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }

    /** This method is called once at the init of the OpMode. **/
    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();

        intake = new IntakeController(hardwareMap);
        intake.stop();
        shooter = new ShooterController(hardwareMap);

        intake.setTransferState(true);
        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);
        follower.setMaxPower(1);

        shooter.debug(telemetry,new TelemetryPacket());
    }

    /** This method is called continuously after Init while waiting for "play". **/
    @Override
    public void init_loop() {}

    /** This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system **/
    @Override
    public void start() {
        opmodeTimer.resetTimer();
        shooter.shoot();
        shooter.setTarget(1700);
        setPathState(0);
    }

    /** We do not use this because everything should automatically disable **/
    @Override
    public void stop() {}
}