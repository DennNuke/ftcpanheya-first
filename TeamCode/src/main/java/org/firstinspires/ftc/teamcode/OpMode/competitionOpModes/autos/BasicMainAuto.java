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

@Autonomous(name = "BLUEE", group = "112")
@Configurable // Panels
public class BasicMainAuto extends OpMode {

    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    public Follower follower; // Pedro Pathing follower instance
    IntakeController intake;
    ShooterController shooter;
    HeadingController heading;
    AprilTagController apc;
    Alliance alliance = Alliance.BLUE;
    private int pathState = -1; // Start state triggers first path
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
        pathState = -1; // Begin by following first path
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
            case -1:
                follower.followPath(paths.pair1Shoot);
                shooter.shoot(36,alliance);
                isOkToNext = false;
                setPathState(0);
                break;

            case 0:
                if (!follower.isBusy()) {
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    shooter.shoot(36,alliance);
                    if(timer.milliseconds() > 2000){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 500){
                        intake.setTransferState(true);
                        intake.intake();
                    }else if(timer.milliseconds() > 100){
                        intake.stop();
                    }else{
                        intake.outtake();
                    }
                    if(isOkToNext) {
                        reseto();
                        follower.followPath(paths.pair2Prepare);
                        setPathState(2);
                        isTr = false;
                    }
                }
                break;
            case 2:
                if (!follower.isBusy()) {
                    intake.intake();
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    if(timer.milliseconds() > 1300){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 1200){
                        intake.intake();
                    }
                    else if(timer.milliseconds() > 1000){
                        intake.outtake();
                    }else{
                        intake.intake();
                    }
                    follower.followPath(paths.pair2Intake);
                    if(isOkToNext) {
                        setPathState(97);
                        isTr = false;
                        timer.reset();
                        isOkToNext = false;
                    }
                }
                break;
            case 97:
                if (!follower.isBusy()) {
                    intake.intake();
                    follower.followPath(paths.gateOpen);
                    setPathState(3);
                    isTr = false;
                    timer.reset();
                    isOkToNext = false;
                }

            case 3:
                if (!follower.isBusy()) {
                    follower.followPath(paths.pair2Shoot);
                    setPathState(4);
                    shooter.shoot(apc.getBlueGoalDis(),alliance);
                    isOkToNext = false;
                    isTr = false;
                    pathTimer.resetTimer();
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    shooter.shoot(apc.getBlueGoalDis(),alliance);
                    if(timer.milliseconds() > 2000){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 300){
                        intake.setTransferState(true);
                        intake.intake();
                    }else if(timer.milliseconds() > 200){
                        intake.stop();
                    }else{
                        intake.outtake();
                    }
                    if(isOkToNext) {
                        reseto();
                        follower.followPath(paths.pair3Prepare);
                        setPathState(5);
                        isTr = false;
                    }
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    intake.intake();
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    if(timer.milliseconds() > 1600){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 1300){
                        intake.intake();
                    }
                    else if(timer.milliseconds() > 1200){
                        intake.outtake();
                    }else{
                        intake.intake();
                    }
                    follower.followPath(paths.pair3Intake);
                    if(isOkToNext) {
                        setPathState(6);
                        isTr = false;
                        timer.reset();
                    }
                }
                break;

            case 6:
                if (!follower.isBusy()) {
                    follower.followPath(paths.pair3Shoot);
                    setPathState(7);
                    shooter.shoot(apc.getBlueGoalDis(),alliance);
                    isOkToNext = false;
                }
                break;

            case 7:
                if (!follower.isBusy()) {
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    shooter.shoot(apc.getBlueGoalDis(),alliance);
                    if(timer.milliseconds() > 2300){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 200){
                        intake.setTransferState(true);
                        intake.intake();
                    }else{
                        intake.outtake();
                    }
                    if(isOkToNext) {
                        reseto();
                        follower.followPath(paths.pair4Prepare);
                        setPathState(8);
                        isTr = false;
                    }
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    intake.intake();
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    if(timer.milliseconds() > 2000){
                        isOkToNext = true;
                    }if(timer.milliseconds() > 1300){
                        intake.intake();
                    }
                    else if(timer.milliseconds() > 1200){
                        intake.outtake();
                    }else{
                        intake.intake();
                    }
                    follower.followPath(paths.pair4Intake);
                    if(isOkToNext) {
                        setPathState(9);
                        isTr = false;
                        timer.reset();
                    }
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    follower.followPath(paths.pair4Shoot);
                    setPathState(10);
                    shooter.shoot(130.2,alliance);
                    isTr = false;
                    isOkToNext = false;
                }
                break;

            case 10:
                if (!follower.isBusy()) {
                    if(!isTr){
                        isTr = true;
                        timer.reset();
                    }
                    shooter.shoot(apc.getBlueGoalDis(),alliance);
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
                        follower.followPath(paths.leave);
                        shooter.stop();
                        intake.stop();
                        setPathState(100);
                        intake.intake();
                    }
                }
                break;

//            case 11:
//                if (!follower.isBusy()) {
//                    follower.followPath(paths.pair5Shoot);
//                    setPathState(12);
//                    shooter.shoot(130,alliance);
//                    isTr = false;
//                }
//                break;
//
//            case 12:
//                if (!follower.isBusy()) {
//                    if(!isTr){
//                        isTr = true;
//                        timer.reset();
//                    }
//                    shooter.shoot(apc.getBlueGoalDis(),alliance);
//                    if(timer.milliseconds() > 3000){
//                        isOkToNext = true;
//                    }if(timer.milliseconds() > 600){
//                        intake.setTransferState(true);
//                        intake.intake();
//                    }else if(timer.milliseconds() > 300){
//                        intake.stop();
//                    }
//                    else{
//                        intake.outtake();
//                    }
//                    if(isOkToNext) {
//                        reseto();
//                        follower.followPath(paths.leave);
//                        shooter.stop();
//                        intake.stop();
//                        setPathState(100);
//                        intake.intake();
//                    } // End state
//                }
//                break;
//
//            case 100:
//                // Finished all paths, do nothing or stop
//                break;
        }
    }
    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }
        public static class Poses {

            public static final Pose START = new Pose(25.497, 127.869, Math.toRadians(139));

            public static final Pose PAIR1_SHOOT_END = new Pose(44.164, 111.082);
            public static final Pose PAIR2_PREPARE_END = new Pose(49, 84.000);
            public static final Pose PAIR2_INTAKE_END = new Pose(14.5, 84.000);
            public static final Pose PAIR2_SHOOT_END = new Pose(60.541, 84.000);
            public static final Pose PAIR3_PREPARE_END = new Pose(50, 60.000);
            public static  final Pose PAIR3_INTAKE_END = new Pose(6, 60.000);
            public static  final Pose GATE_OPEN_END = new Pose(14.37, 72.96);
            public static  final Pose PAIR3_SHOOT_END = new Pose(65.7, 75.73);
            public static  final Pose PAIR4_PREPARE_END = new Pose(48, 35.6);
            public static  final Pose PAIR4_INTAKE_END = new Pose(6, 36);
            public static  final Pose PAIR4_SHOOT_END = new Pose(50, 18.492);
            public static final Pose PAIR5_INTAKE_END = new Pose(10.426, 10.230);
            public static final Pose PAIR5_SHOOT_END = new Pose(59.016, 18.492);
            public static final Pose LEAVE_END = new Pose(34.37, 72.96);
        }
        public static class Paths {

            public PathChain pair1Shoot;
            public PathChain pair2Prepare;
            public PathChain pair2Intake;
            public PathChain pair2Shoot;
            public PathChain pair3Prepare;
            public PathChain pair3Intake;
            public PathChain gateOpen;
            public PathChain pair3Shoot;
            public PathChain pair4Prepare;
            public PathChain pair4Intake;
            public PathChain pair4Shoot;
            public PathChain pair5Intake;
            public PathChain pair5Shoot;
            public PathChain leave;

            public Paths(Follower follower) {

                pair1Shoot = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.START, Poses.PAIR1_SHOOT_END))
                        .setLinearHeadingInterpolation(Math.toRadians(135.79),Math.toRadians(145.79))
                        .build();

                pair2Prepare = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR1_SHOOT_END, Poses.PAIR2_PREPARE_END))
                        .setLinearHeadingInterpolation(Math.toRadians(135.79), Math.toRadians(180))
                        .build();

                pair2Intake = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR2_PREPARE_END, Poses.PAIR2_INTAKE_END))
                        .setConstantHeadingInterpolation(Math.toRadians(180))
                        .build();

                pair2Shoot = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR2_INTAKE_END, Poses.PAIR2_SHOOT_END))
                        .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(138))
                        .build();

                pair3Prepare = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR2_SHOOT_END, Poses.PAIR3_PREPARE_END))
                        .setLinearHeadingInterpolation(Math.toRadians(138), Math.toRadians(180))
                        .build();

                pair3Intake = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR3_PREPARE_END, Poses.PAIR3_INTAKE_END))
                        .setTangentHeadingInterpolation()
                        .build();

                gateOpen = follower.pathBuilder()
                        .addPath(new BezierCurve(
                                Poses.PAIR2_INTAKE_END,
                                new Pose(27.54, 79.08),
                                Poses.GATE_OPEN_END))
                        .setConstantHeadingInterpolation(Math.toRadians(180))
                        .build();

                pair3Shoot = follower.pathBuilder()
                        .addPath(new BezierCurve(Poses.GATE_OPEN_END,
                                new Pose(15,26),
                                Poses.PAIR3_SHOOT_END))
                        .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(132))
                        .build();

                pair4Prepare = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR3_SHOOT_END, Poses.PAIR4_PREPARE_END))
                        .setLinearHeadingInterpolation(Math.toRadians(137), Math.toRadians(180))
                        .build();

                pair4Intake = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR4_PREPARE_END, Poses.PAIR4_INTAKE_END))
                        .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                        .build();

                pair4Shoot = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR4_INTAKE_END, Poses.PAIR4_SHOOT_END))
                        .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(116))
                        .build();

//                pair5Intake = follower.pathBuilder()
//                        .addPath(new BezierLine(Poses.PAIR4_SHOOT_END, Poses.PAIR5_INTAKE_END))
//                        .setTangentHeadingInterpolation()
//                        .build();
//
//                pair5Shoot = follower.pathBuilder()
//                        .addPath(new BezierLine(Poses.PAIR5_INTAKE_END, Poses.PAIR5_SHOOT_END))
//                        .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(116))
//                        .build();

                leave = follower.pathBuilder()
                        .addPath(new BezierLine(Poses.PAIR4_SHOOT_END, Poses.LEAVE_END))
                        .setLinearHeadingInterpolation(Math.toRadians(119), Math.toRadians(180))
                        .build();
            }
        }
}
