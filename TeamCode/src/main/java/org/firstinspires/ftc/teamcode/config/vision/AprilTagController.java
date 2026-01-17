package org.firstinspires.ftc.teamcode.config.vision;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.opencv.core.Mat;

import java.util.List;

public class AprilTagController {
    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera
    private Position cameraPosition = new Position(DistanceUnit.INCH,
            0, 0, 0, 0);
    private YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
            0, -90, 0, 0);
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    public AprilTagController(HardwareMap h){
        initAprilTag(h);
    }
    public AprilTagPoseFtc getAprilTagPose(int id){
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null && detection.id == id) {
                return detection.ftcPose;
            }
        }
        return null;
    }
    private void initAprilTag(HardwareMap hardwareMap) {

        aprilTag = new AprilTagProcessor.Builder()
                .setCameraPose(cameraPosition, cameraOrientation)
                .build();
        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }
        builder.addProcessor(aprilTag);

        visionPortal = builder.build();

    }   // end method initAprilTag()
    // end method initAprilTag()
    public void resume(){
        visionPortal.resumeStreaming();
    }
    public void stop(){
        visionPortal.stopStreaming();
    }
    public void close(){
        visionPortal.close();
    }
    public double getBlueGoalDis(){
        AprilTagPoseFtc pose = getAprilTagPose(67);
        if(pose != null){
            return Math.sqrt(Math.pow(Math.abs(pose.x),2) + Math.pow(Math.abs(pose.y),2)) ;
        }
        return 0;
    }
    public double getBlueGoalAngle(){
        AprilTagPoseFtc pose = getAprilTagPose(200);
        if(pose != null){
            return Math.toDegrees(Math.asin((pose.x )/getBlueGoalDis()));
        }
        return 0;
    }
    public double getRedGoalAngle(){
        AprilTagPoseFtc pose = getAprilTagPose(240);
        if(pose != null){
            return Math.toDegrees(Math.asin((pose.x )/getRedGoalDis()));
        }
        return 0;
    }
    public double getRedGoalDis(){
        AprilTagPoseFtc pose = getAprilTagPose(240);
        if(pose != null){
            return Math.sqrt(Math.pow(Math.abs(pose.x),2) + Math.pow(Math.abs(pose.y),2)) ;
        }
        return 0;
    }
    public void debug(Telemetry telemetry){
        telemetry.addData("Blue dis",getBlueGoalDis());
        telemetry.addData("Blue angle",getBlueGoalAngle());
        telemetry.addData("Red dis",getRedGoalDis());
        telemetry.addData("Red angle",getRedGoalAngle());
    }
}
