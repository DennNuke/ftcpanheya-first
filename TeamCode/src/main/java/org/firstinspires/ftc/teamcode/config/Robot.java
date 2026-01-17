package org.firstinspires.ftc.teamcode.config;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.subsystems.HeadingController;
import org.firstinspires.ftc.teamcode.config.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.config.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.config.utils.Alliance;
import org.firstinspires.ftc.teamcode.config.utils.InputScaler;
import org.firstinspires.ftc.teamcode.config.vision.AprilTagController;

public class Robot {
    Motor lf,lb,rf,rb;
    MecanumDrive drive;
    IntakeController intake;
    HeadingController heading;
    ShooterController shooter;
    AprilTagController apc;

    TelemetryPacket packet;
    FtcDashboard dash;

    Alliance alliance;

    ElapsedTime timer,delayTimer;
    ElapsedTime cameraTimer;
    ElapsedTime stuckTimer,stuckTimerLong;


    double SIXSEEVEEEN = 67;
    double SIXSEEVEEN = 67;
    double SIXSEEVEN = 67;
    double SIXSEVEN = 67;
    double SIXSEEVEEEEEN = 67;
    double SIXSEEVEEEEEEEN = 67;


    double deltaTime,camDeltaTime,stuckTime,stuckTimeLong,delayT;
    double xP,yP,turnP;
    boolean isRoboCentric = false;
    boolean isAutoAim = false;
    boolean isDrive = true;
    boolean isTr = false;
    public Robot(HardwareMap hw,Alliance al){

        lf = new Motor(hw,"lf");
        lb = new Motor(hw,"lb");
        rf = new Motor(hw,"rf");
        rb = new Motor(hw,"rb");

        lf.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        lb.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        rf.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        rb.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        lf.setRunMode(Motor.RunMode.RawPower);
        lb.setRunMode(Motor.RunMode.RawPower);
        rf.setRunMode(Motor.RunMode.RawPower);
        rb.setRunMode(Motor.RunMode.RawPower);

        rb.setInverted(true);
        rf.setInverted(true);
        lf.setInverted(true);
        lb.setInverted(true);

        drive = new MecanumDrive(lf,rf,lb,rb);

        intake = new IntakeController(hw);
        heading = new HeadingController(hw);
        shooter = new ShooterController(hw);
        apc = new AprilTagController(hw);

        alliance = al;

        timer = new ElapsedTime();
        cameraTimer = new ElapsedTime();
        stuckTimer = new ElapsedTime();
        stuckTimerLong = new ElapsedTime();
        delayTimer = new ElapsedTime();
        delayT = 0;

        packet = new TelemetryPacket();
        dash =  FtcDashboard.getInstance();
    }

    public void drive(double x,double y,double turn,boolean roboCentric){
        isDrive = true;
        xP = x;
        yP = y;
        isRoboCentric = roboCentric;
        heading.deviateTargetHeading(turn,deltaTime);
    }
    public void drive(double x,double y,boolean roboCentric){
        isDrive = true;
        xP = x;
        yP = y;
        isRoboCentric = roboCentric;
    }

    public void autoAim(){
        isAutoAim = true;
        isDrive = true;
        if(camDeltaTime > 0.02){
            if(apc.getAprilTagPose(alliance == Alliance.BLUE?20:24) != null){
                heading.setTargetHeading(heading.getHeading() -
                        (alliance == Alliance.BLUE?
                                apc.getBlueGoalAngle():
                                apc.getRedGoalAngle()));
            }
        }
    }
    public void stopAutoAim(){
        isAutoAim = false;
    }
    public void stopDrive(){
        isAutoAim = false;
        isDrive = false;
    }
    public void start(){
        heading.resetPinpoint();
        heading.reset();
        shooter.stop();
        intake.stop();
        intake.setTransferState(false);
    }
    public void start_loop(){
        heading.reset();
    }

    public void shoot(){
        if(camDeltaTime > 0.02) {
            if(alliance == Alliance.RED)
                shooter.shoot(apc.getRedGoalDis(),alliance);
            else if(alliance == Alliance.BLUE)
                shooter.shoot(apc.getBlueGoalDis(),alliance);
            cameraTimer.reset();
        }
    }
    public void shoot(double d){
        shooter.shoot(d,alliance);
    }
    public void delay(double t){

    }
    public void isBusy(){

    }
    public void transfer(){
        isTr = (stuckTime > 0.2);
        if(shooter.isBusy()){
            return;
        }
        if(isTr) {
            intake.intake();
            intake.setTransferState(true);
        }else{
            stuckTimerLong.reset();
            intake.outtake();
            intake.setTransferState(false);
        }
    }
    public void intake(){
        intake.correctIntake();
        intake.setTransferState(false);
    }
    public void outtake(){
        intake.outtake();
        intake.setTransferState(false);
    }
    public void iStop(){
        intake.stop();
        intake.setTransferState(false);
        if(isTr && !shooter.isBusy() && intake.isStuck())
            stuckTimer.reset();
    }
    public void sStop(){
        shooter.stop();
    }
    public void stop(){
        apc.close();
    }
    public void update(){
        deltaTime = timer.milliseconds()/1000;
        timer.reset();
        camDeltaTime = cameraTimer.milliseconds()/1000;
        stuckTime = stuckTimer.milliseconds()/1000;
        stuckTimeLong = stuckTimerLong.milliseconds()/1000;
        delayT = delayTimer.milliseconds()/1000;
        heading.readSensorValues();

        if(camDeltaTime > 0.02 && shooter.getShoot() && shooter.getTarget() != 0) {
            if(alliance == Alliance.RED)
                shooter.shoot(apc.getRedGoalDis(),alliance);
            else if(alliance == Alliance.BLUE)
                shooter.shoot(apc.getBlueGoalDis(),alliance);
            cameraTimer.reset();
        }

        if(isDrive){
            double turnPower = 0;
            {
                heading.deviateTargetHeading(turnP,deltaTime);
            }

            turnPower = -heading.calculateTurnPower();
//            drive.driveRobotCentric(1,1,0);
//            drive.driveFieldCentric(xP,yP,turnPower//,0.00);
//                    ,heading.getHeading());
        }


        intake.update();
        shooter.update();
    }
    public void debug(Telemetry telemetry){
        heading.debug(telemetry);

        shooter.debug(telemetry,packet);
        telemetry.addData("is shooter busy",shooter.isBusy());
        telemetry.addData("is intake stuck",intake.isStuck());
        telemetry.addData("turnP",turnP);
        telemetry.addData("turn power",turnP);
        telemetry.addData("isDrive",isDrive);
        telemetry.addData("xP",xP);
        telemetry.addData("yP",yP);

        apc.debug(telemetry);
        dash.sendTelemetryPacket(packet);
        telemetry.update();
    }

}
