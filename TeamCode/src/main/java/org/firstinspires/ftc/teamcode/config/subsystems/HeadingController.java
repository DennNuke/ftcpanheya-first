package org.firstinspires.ftc.teamcode.config.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
public class HeadingController {
    GoBildaPinpointDriver pinpoint;

    private static double currentHeading = 0;
    private double currentRaw = 0;
    private static double targetHeading = 0;

    public static double incrementCoefficient = 250;

    public static double kP = 0.03, kI = 0.0, kD = 0.003;
    private final PIDController controller;
    public double headingOffset;

    public double prevRawHeading = 0;

    public HeadingController(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(-4.7, -3.1, DistanceUnit.INCH); //these are tuned for 3110-0002-0001 Product Insight #1
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
        controller = new PIDController(kP, kI, kD);
    }

    ElapsedTime resetTimer = new ElapsedTime();

    public static void resetTarget(){
        targetHeading = currentHeading;
    }
    public static void setTargetHeading(double heading) {targetHeading = heading;}

    public void resetPinpoint(){
        currentHeading = 0;
        headingOffset = 0;
        targetHeading = 0;
        controller.reset();
        resetTimer.reset();
        pinpoint.resetPosAndIMU();
    }

    boolean wasNan = false;

    public void reset() {
        double rawHeading = pinpoint.getHeading(AngleUnit.DEGREES);
        if (!Double.isFinite(rawHeading))
            wasNan = true;
        currentHeading = 0;
        targetHeading = 0;
        controller.reset();
    }

    public void readSensorValues() {
        pinpoint.update();
        currentRaw  = pinpoint.getHeading(AngleUnit.DEGREES);

        double deltaHeading = currentRaw - prevRawHeading;

        prevRawHeading = currentRaw;
        if (Double.isFinite(deltaHeading))
            currentHeading += deltaHeading;

        while (currentHeading - targetHeading > 180)
            currentHeading -= 360;
        while (currentHeading - targetHeading < -180)
            currentHeading += 360;
    }

    public static double getCappedCurrentHeading(){
        double cappedCurrent = currentHeading;
        while (cappedCurrent < 0)
            cappedCurrent += 360;
        while (cappedCurrent > 360)
            cappedCurrent -= 360;

        return cappedCurrent;
    }

    public static double getTargetHeading() {
        return targetHeading;
    }

    public double getX(){
        return pinpoint.getPosX(DistanceUnit.INCH);
    }
    public double getY(){
        return pinpoint.getPosY(DistanceUnit.INCH);
    }
    public double getXX(){
        return pinpoint.getEncoderX();
    }


    public void deviateTargetHeading(double deviation, double deltaTime) {
        targetHeading -= deviation * incrementCoefficient * deltaTime;
    }
    public double calculateTurnPower() {
        controller.setPID(kP, kI, kD);
        return -controller.calculate(currentHeading, targetHeading);
    }

    public double getHeading() {
        return currentHeading;
    }

    public void debug(Telemetry telemetry) {
        telemetry.addData("target heading", targetHeading);
        telemetry.addData("current heading", currentHeading);
        telemetry.addData("current raw", currentRaw);
        telemetry.addData("prev raw", prevRawHeading);
        telemetry.addData("was Nan", wasNan);
        telemetry.addData("x", pinpoint.getPosX(DistanceUnit.CM));
        telemetry.addData("y", pinpoint.getPosY(DistanceUnit.CM));
    }
}
