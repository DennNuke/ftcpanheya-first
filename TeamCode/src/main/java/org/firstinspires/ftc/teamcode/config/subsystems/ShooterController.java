package org.firstinspires.ftc.teamcode.config.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.utils.Alliance;


@Config
public class ShooterController {

    MotorEx rShooter,lShooter;
    Servo hoodServo1,hoodServo2;
    public static double hoodPos = 0;
    public static double targetVelocity = 0;
    public static boolean isShoot = false;
    public static double rkP=0.002,rkS=0.01 ,rkV=0.00045;

    public ShooterController(HardwareMap hardwareMap){
        rShooter = new MotorEx(hardwareMap,"rShooter");
        rShooter.setRunMode(Motor.RunMode.RawPower);
        rShooter.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        rShooter.setInverted(true);

        lShooter = new MotorEx(hardwareMap,"lShooter");
        lShooter.setRunMode(Motor.RunMode.RawPower);
        lShooter.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        lShooter.setInverted(false);

        hoodServo1 = hardwareMap.get(Servo.class,"hood1");
        hoodServo1.setDirection(Servo.Direction.FORWARD);
        hoodServo2 = hardwareMap.get(Servo.class,"hood2");
        hoodServo2.setDirection(Servo.Direction.REVERSE);
    }
    public void shoot(){
        isShoot = true;
    }
    public void shoot(double dis, Alliance a){
        isShoot = true;
        if(dis >= 30){
            if(a == Alliance.BLUE){
                setTarget(funcFlyB(dis));
                setHoodPos(funcHoodB(dis));
            }else {
                setTarget(funcFlyR(dis));
                setHoodPos(funcHoodR(dis));
            }
        }

    }
    public void stop(){
        isShoot = false;
    }
    public boolean getShoot(){return isShoot;}
    double adjustment;

    public void update(){
        setHoodServos(hoodPos);
        if(!isShoot){
            rShooter.set(0);
            lShooter.set(0);
            return;
        }
        double currentVel = rShooter.getVelocity();
        double kCalculation = rkS * Math.signum(targetVelocity) + rkV * targetVelocity;
        double error = targetVelocity - currentVel;
        adjustment = kCalculation + (error*rkP);
        setPower(adjustment);
    }
    public void setHoodPos(double pos){
        hoodPos = pos;
    }
    public double getTarget() {
        return targetVelocity;
    }
    public void setTarget(double t){
        targetVelocity = t;
    }


    public double getVelocity() {
        return lShooter.getVelocity();
    }
    public boolean isBusy(){
        return Math.abs(getVelocity() - targetVelocity) > 70;
    }
    private void setPower(double p) {
        rShooter.set(p);
        lShooter.set(p);
    }
    private void setHoodServos(double pos){
        hoodServo1.setPosition(pos);
        hoodServo2.setPosition(pos);
    }
    private double funcFlyB(double x){
        return 3.7523*x+1065.666;
    }
    private double funcFlyR(double x){
        return 3.7523*x+1065.666;
    }
    private double funcHoodB(double x){
        return 0.00356472795*x+0.19238274;
    }
    private double funcHoodR(double x){
        return 0.00356472795*x+0.19238274;
    }

    public void debug(Telemetry telemetry, TelemetryPacket packet) {
        telemetry.addData("rpower", adjustment);
        telemetry.addData("rShooter vel: ", rShooter.getVelocity());
        telemetry.addData("lShooter vel: ", lShooter.getVelocity());
        telemetry.addData("shooter target: ", targetVelocity);

        packet.put("adjustment", adjustment);
        packet.put("R vel", rShooter.getVelocity());
        packet.put("L vel", lShooter.getVelocity());
        packet.put("target", targetVelocity);
    }
}
