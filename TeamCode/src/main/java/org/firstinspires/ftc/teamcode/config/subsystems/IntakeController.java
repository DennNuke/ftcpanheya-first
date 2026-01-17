package org.firstinspires.ftc.teamcode.config.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class IntakeController {
    MotorEx intake;
    Servo tr1,tr2;
    public static double speed = 1;
    boolean wasIntake = false;
    public enum IntakeState{
        INTAKE(0.5),
        OUTTAKE(-0.5),
        STOP(0);

        final double direction;
        IntakeState(double dir){
            direction = dir;
        }
    }
    IntakeState intakeState;
    public static double transferPos = 0.97,untransferPos = 1;
    public static double servoPos = untransferPos;
    public static boolean isTransfer = false;
    boolean isStuckForLong = false;

    public IntakeController(HardwareMap hardwareMap){
        intake = new MotorEx(hardwareMap,"intake");

        intake.setRunMode(Motor.RunMode.RawPower);
        intake.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        intake.setInverted(false);

        tr1 = hardwareMap.get(Servo.class,"tr1");
        tr1.setDirection(Servo.Direction.FORWARD);
        tr2 = hardwareMap.get(Servo.class,"tr2");
        tr2.setDirection(Servo.Direction.REVERSE);

        intakeState = IntakeState.STOP;

    }

    public void setSpeed(double speed) {
        IntakeController.speed = speed;
    }
    public void setServoPos(double pos){
        servoPos = pos;
    }
    public void setTransferState(boolean transferState){
        isTransfer = transferState;
        if(isTransfer){
            servoPos = transferPos;
        }else{
            servoPos = untransferPos;
        }
    }
    public boolean isStuck(){
        return Math.abs (intake.getVelocity())
                - Math.abs (intakeState.direction * speed)<300;

    }
    public boolean getTransferState(){return isTransfer;}
    public void intake(){
        intakeState = IntakeState.INTAKE;
    }
    public void correctIntake(){
        intake();
        if(!wasIntake) {
            wasIntake = true;
            outtake();
        }
    }
    public void outtake(){
        intakeState = IntakeState.OUTTAKE;
    }
    public void stop(){
        intakeState = IntakeState.STOP;
        wasIntake = false;
    }
    public void update(){
        intake.set(intakeState.direction * speed);
        tr1.setPosition(servoPos);
        tr2.setPosition(servoPos-0.36);
    }

}
