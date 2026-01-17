package org.firstinspires.ftc.teamcode.config.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class LiftController {
    public static boolean AUTO_RAN = false;

    private final MotorEx liftMotor;
    private final PIDFController controller;
    public static double kP = 0.005, kI = 0.000,
            kD = 0.0001,
            kF = 0.00009;
//	    	kD = 0.0002;
    private static double currentPosition = 0;
    private static double currentVelocity = 0;
    double targetPosition = 0;
    double maxParkLiftPosition = 500;
    double power = 0;

    public LiftController(HardwareMap hardwareMap) {
        liftMotor = new MotorEx(hardwareMap, "l");

        liftMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        liftMotor.setRunMode(Motor.RunMode.RawPower);

        controller = new PIDFController(kP, kI, kD, kF);
        controller.setIntegrationBounds(500, 500);
        controller.setTolerance(50, 10);
    }

    public void reset() {
        controller.reset();
        liftMotor.resetEncoder();
    }

    public double getCurrentPosition(){
        return currentPosition;
    }

    public boolean forced = false;
    public void forceMove(double power){
        liftMotor.set(power);
        forced = true;
    }
    public void setTargetPosition(double pos){
        targetPosition = pos;
    }

    public boolean isBusy(){
        return Math.abs(currentPosition - targetPosition) > 60 || currentVelocity > 50;
    }

    public boolean isAlmostThere(){
        return Math.abs(currentPosition - targetPosition) < 400;
    }

    public void update() {
        controller.setPIDF(kP, kI, kD, kF);

        currentPosition = liftMotor.getCurrentPosition();
        currentVelocity = liftMotor.getVelocity();
        power = controller.calculate(currentPosition, targetPosition);

        if (Double.isInfinite(currentPosition))
            throw new RuntimeException("infinite current");
        if (Double.isInfinite(power))
            throw new RuntimeException("infinite power");
        if (Double.isInfinite(targetPosition))
            throw new RuntimeException("infinite target");
        if (!forced){
            liftMotor.set(power);
        }
        forced = false;
    }

    public double getTotalCurrentDraw(){
        return liftMotor.motorEx.getCurrent(CurrentUnit.MILLIAMPS) / 1000.0;
    }

    public void debug(Telemetry telemetry) {
        telemetry.addData("lift target", targetPosition);
        telemetry.addData("lift current", currentPosition);
        telemetry.addData("lift power", power);
    }
}
