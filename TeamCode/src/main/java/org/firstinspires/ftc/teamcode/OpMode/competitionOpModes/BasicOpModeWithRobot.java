package org.firstinspires.ftc.teamcode.OpMode.competitionOpModes;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.Robot;
import org.firstinspires.ftc.teamcode.config.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.config.utils.Alliance;
import org.firstinspires.ftc.teamcode.config.utils.DennyGamepad;
import org.firstinspires.ftc.teamcode.config.utils.InputScaler;

import java.util.List;

@Disabled
@TeleOp(name = "ya ebal",group = "113")
public class BasicOpModeWithRobot extends OpMode {
    private Follower follower;
    List<LynxModule> allHubs;
    public static Pose startingPose = new Pose(72,8.5);
    Robot robot;
    Alliance a;

    DennyGamepad driver1, driver2;

    @Override
    public void init() {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose == null ? new Pose() : startingPose);
        follower.update();

        a = Alliance.BLUE;
        robot = new Robot(hardwareMap,a);

        driver1 = new DennyGamepad(gamepad1);
        driver2 = new DennyGamepad(gamepad2);
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
        robot.start();
    }

    @Override
    public void init_loop() {
        robot.start_loop();
    }

    @Override
    public void loop() {

        for (LynxModule hub : allHubs)
            hub.clearBulkCache();

        double forwardInput = -driver1.getLeftY();
        double leftInput = -driver1.getLeftX();
        double turnInput = driver1.getRightX();

        double forwardOutput = 0;
        double leftOutput = 0;
        double turnDeviateOutput = 0;

        forwardOutput = InputScaler.scaleInputHigh(forwardInput);
        leftOutput = InputScaler.scaleInputHigh(leftInput);
        turnDeviateOutput = InputScaler.scaleInputHigh(turnInput);
        telemetry.addData("1",forwardOutput);
        if(driver1.getButton(GamepadKeys.Button.A)){
            robot.drive(leftOutput,forwardOutput,true);
            robot.autoAim();
        }else{
            robot.drive(leftOutput,forwardOutput,turnDeviateOutput,true);
        }
        robot.debug(telemetry);
        robot.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
