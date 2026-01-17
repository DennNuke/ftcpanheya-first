package org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.autos;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.config.subsystems.HeadingController;
import org.firstinspires.ftc.teamcode.config.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.config.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.config.utils.Alliance;
import org.firstinspires.ftc.teamcode.config.vision.AprilTagController;

@Autonomous(name = "Blue Far", group = "111")
@Configurable // Panels
public class BlueFarAuto extends OpMode {

    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    public Follower follower; // Pedro Pathing follower instance
    IntakeController intake;
    ShooterController shooter;
    HeadingController heading;
    AprilTagController apc;
    Alliance alliance = Alliance.RED;
    private int pathState = -2; // Start state triggers first path
    private Paths paths;

    private Timer pathTimer;
    private Timer opmodeTimer;
    private ElapsedTime timer;
    private boolean isTr = false;
    Poses poses;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Poses.START);

        intake = new IntakeController(hardwareMap);
        shooter = new ShooterController(hardwareMap);
//        heading = new HeadingController(hardwareMap);
        apc = new AprilTagController(hardwareMap);
        timer = new ElapsedTime();

        paths = new Paths(follower);

        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();

        telemetry.addLine("Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        shooter.stop();
        intake.stop();
        intake.setTransferState(false);
        pathState = -2; // Begin by following first path
        pathTimer.resetTimer();
        opmodeTimer.resetTimer();
    }

    @Override
    public void loop() {
        follower.update();
        intake.update();
        shooter.update();

        autonomousPathUpdate();

        telemetry.addData("Path State", pathState);
        telemetry.addData("Pose X", follower.getPose().getX());
        telemetry.addData("Pose Y", follower.getPose().getY());
        telemetry.addData("Pose Heading (deg)", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("timer",timer.milliseconds());
        telemetry.update();
    }
    boolean isOkToNext = false;
    private void reseto(){
        isOkToNext = false;
        intake.setTransferState(false);
        shooter.stop();
        isTr = false;
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case -2:
                follower.followPath(paths.pair1Shoot);
                shooter.shoot(136,alliance);
                isOkToNext = false;
                setPathState(-1);
                break;
            case -1:
                if (!follower.isBusy()) {
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    shooter.shoot(apc.getRedGoalDis(),alliance);
                    if(timer.milliseconds() > 3200){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 600){
                        intake.setTransferState(true);
                        intake.intake();
                    }else if(timer.milliseconds() > 100){
                        intake.stop();
                    }
                    else{
                        intake.outtake();
                    }
                    if(isOkToNext) {
                        reseto();
                        //follower.followPath(paths.pair5Intake);
                        setPathState(0);
                        isTr = false;
                    }
                }
                break;
            case 0:
                intake.intake();
                if (!follower.isBusy()) {
                    follower.followPath(paths.firstIntakePrepear);
                    setPathState(90);
                    isTr = false;
                    timer.reset();
                    isOkToNext = false;
                }

                break;
            case 90:
                if (!follower.isBusy()) {
                    follower.followPath(paths.firstIntakeIntake);
                    setPathState(91);
                }
            case 91:
                if (!follower.isBusy()) {
                    follower.followPath(paths.firstIntakeBack);
                    timer.reset();
                    setPathState(92);
                }
            case 92:
                if (!follower.isBusy()) {
                    follower.followPath(paths.firstIntakeIntake);
                    if(timer.milliseconds() > 1500){
                        setPathState(2);
                    }
                }
            case 2:
                if (!follower.isBusy()) {
                    follower.followPath(paths.pair5Shoot);
                    shooter.shoot(137,alliance);
                    setPathState(3);
                }
                break;
            case 3:
                if (!follower.isBusy()) {
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    shooter.shoot(apc.getRedGoalDis(),alliance);
                    if(timer.milliseconds() > 3000){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 600){
                        intake.setTransferState(true);
                        intake.intake();
                    }else if(timer.milliseconds() > 100){
                        intake.stop();
                    }
                    else{
                        intake.outtake();
                    }
                    if(isOkToNext) {
                        reseto();
                        shooter.stop();
                        intake.stop();
                        setPathState(67);
                        timer.reset();
                    }
                }
                break;
            case 67:
                if(!follower.isBusy()){
                    if(timer.milliseconds()>5000){
                        follower.followPath(paths.pair5Intake);
                        setPathState(4);
                    }
                }
                break;
            case 4:
                intake.intake();
                if (!follower.isBusy()) {
                    follower.followPath(paths.firstIntakePrepear);
                    setPathState(80);
                    isTr = false;
                    timer.reset();
                    isOkToNext = false;
                }
                break;
            case 80:
                if (!follower.isBusy()) {
                    follower.followPath(paths.firstIntakeIntake);
                    setPathState(81);
                }
            case 81:
                if (!follower.isBusy()) {
                    follower.followPath(paths.firstIntakeBack);
                    timer.reset();
                    setPathState(82);
                }
            case 82:
                if (!follower.isBusy()) {
                    follower.followPath(paths.firstIntakeIntake);
                    if(timer.milliseconds() > 1500){
                        setPathState(5);
                    }
                }
            case 5:
                if (!follower.isBusy()) {
                    follower.followPath(paths.pair5Shoot);
                    shooter.shoot(137,alliance);
                    setPathState(6);
                }
                break;
            case 6:
                if (!follower.isBusy()) {
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    shooter.shoot(apc.getRedGoalDis(),alliance);
                    if(timer.milliseconds() > 3300){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 900){
                        intake.setTransferState(true);
                        intake.intake();
                    }else if(timer.milliseconds() > 100){
                        intake.stop();
                    }
                    else{
                        intake.outtake();
                    }
                    if(isOkToNext) {
                        reseto();
                        follower.followPath(paths.leave);
                        shooter.stop();
                        intake.stop();
                        setPathState(100);
                    }
                }
                break;
        }
    }
    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }
    public static class Poses {

        public static final Pose START = new Pose(63.74, 8.65, Math.toRadians(90));
        public static final Pose PAIR5_INTAKE_END = new Pose(4.852, 10.230);
        public static final Pose PAIR5_SHOOT_END = new Pose(59.016, 18.492);
        public static final Pose LEAVE_END = new Pose(13.262, 10);
        public static final Pose FIRST_INTAKE_PREPEAR = new Pose(19.557, 10);
        public static  final Pose FIRST_INTAKE_END = new Pose(13.262, 10);
    }
    public static class Paths {

        public PathChain pair5Intake;
        public PathChain pair1Shoot;
        public PathChain pair5Shoot;
        public PathChain leave;
        public PathChain firstIntakePrepear,firstIntakeIntake,firstIntakeBack,toStart;
        double shootAngle = 113.5;

        public Paths(Follower follower) {
            pair1Shoot = follower.pathBuilder()
                    .addPath(new BezierLine(Poses.START, Poses.PAIR5_SHOOT_END))
                    .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(shootAngle))
                    .build();
            pair5Intake = follower.pathBuilder()
                    .addPath(new BezierLine(Poses.PAIR5_SHOOT_END, Poses.PAIR5_INTAKE_END))
                    .setTangentHeadingInterpolation()
                    .build();

            pair5Shoot = follower.pathBuilder()
                    .addPath(new BezierLine(Poses.PAIR5_INTAKE_END, Poses.PAIR5_SHOOT_END))
                    .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(shootAngle))
                    .build();

            leave = follower.pathBuilder()
                    .addPath(new BezierLine(Poses.PAIR5_SHOOT_END, Poses.LEAVE_END))
                    .setLinearHeadingInterpolation(Math.toRadians(shootAngle), Math.toRadians(180))
                    .build();

            firstIntakePrepear = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(
                                    Poses.PAIR5_SHOOT_END,
                                    Poses.FIRST_INTAKE_PREPEAR
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(shootAngle),Math.toRadians(180))
                    .build();
            firstIntakeIntake = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(Poses.FIRST_INTAKE_PREPEAR, Poses.FIRST_INTAKE_END)
                    )
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();
            firstIntakeBack = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(Poses.FIRST_INTAKE_END, Poses.FIRST_INTAKE_PREPEAR)
                    )
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();
            toStart = follower
                    .pathBuilder()
                    .addPath(
                            new BezierLine(Poses.PAIR5_SHOOT_END, Poses.START)
                    )
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

        }
    }
}
