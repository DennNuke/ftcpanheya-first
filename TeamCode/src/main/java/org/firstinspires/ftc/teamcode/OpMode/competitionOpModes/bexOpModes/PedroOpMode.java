package org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.bexOpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.subsystems.HeadingController;
import org.firstinspires.ftc.teamcode.config.subsystems.IntakeController;
import org.firstinspires.ftc.teamcode.config.subsystems.ShooterController;
import org.firstinspires.ftc.teamcode.config.utils.Alliance;
import org.firstinspires.ftc.teamcode.config.utils.DennyGamepad;
import org.firstinspires.ftc.teamcode.config.utils.InputScaler;
import org.firstinspires.ftc.teamcode.config.vision.AprilTagController;

import java.util.List;

@TeleOp(name="TeleOppppp",group = "111")
public class PedroOpMode extends OpMode {
    Motor lf,lb,rf,rb;
    MecanumDrive drive;
    HeadingController heading;
    ShooterController shooter;
    IntakeController intake;
    AprilTagController apc;
    List<LynxModule> allHubs;
    DennyGamepad driver1, driver2;
    ElapsedTime timer;
    ElapsedTime cameraTimer;

    TelemetryPacket packet;
    FtcDashboard dash;
    protected Alliance alliance;
    ElapsedTime stuckTimer,stuckTimerLong;

    protected GamepadKeys.Button intakeButton,outtakeButton,transferButton,shooterButton;
    protected GamepadKeys.Trigger intakeTrigger,outtakeTrigger,transferTrigger,shooterTrigger;

    double deltaTime,camDeltaTime,stuckTime,stuckTimeLong;
    boolean isTr = false;

    @Override
    public void init() {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        lf = new Motor(hardwareMap,"lf");
        lb = new Motor(hardwareMap,"lb");
        rf = new Motor(hardwareMap,"rf");
        rb = new Motor(hardwareMap,"rb");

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

        heading = new HeadingController(hardwareMap);
        shooter = new ShooterController(hardwareMap);
        intake = new IntakeController(hardwareMap);

        driver1 = new DennyGamepad(gamepad1);
        driver2 = new DennyGamepad(gamepad2);

//        tr1 = hardwareMap.get(Servo.class,"tr1");
//        tr1.setDirection(Servo.Direction.FORWARD);

        apc = new AprilTagController(hardwareMap);

        timer = new ElapsedTime();
        cameraTimer = new ElapsedTime();
        stuckTimer = new ElapsedTime();
        stuckTimerLong = new ElapsedTime();

        packet = new TelemetryPacket();
        dash =  FtcDashboard.getInstance();
    }
    public void prestart(){
        alliance = Alliance.RED;
    }
    public void buttonInit(){
        intakeButton = null;
        intakeTrigger = GamepadKeys.Trigger.RIGHT_TRIGGER;

        outtakeButton = null;
        outtakeTrigger = GamepadKeys.Trigger.LEFT_TRIGGER;

        transferButton = GamepadKeys.Button.LEFT_BUMPER;
        transferTrigger = null;

        shooterButton = GamepadKeys.Button.RIGHT_BUMPER;
        shooterTrigger = null;
    }
    @Override
    public void start(){
        prestart();
        buttonInit();
        heading.resetPinpoint();
        heading.reset();
        shooter.stop();
        intake.stop();
        intake.setTransferState(false);
    }
    @Override
    public void loop() {
        for (LynxModule hub : allHubs)
            hub.clearBulkCache();
        driver1.readButtons();
        deltaTime = timer.milliseconds()/1000;
        camDeltaTime = cameraTimer.milliseconds()/1000;
        stuckTime = stuckTimer.milliseconds()/1000;
        stuckTimeLong = stuckTimerLong.milliseconds()/1000;
        timer.reset();
        heading.readSensorValues();

        double forwardInput = -driver1.getLeftY();
        double leftInput = -driver1.getLeftX();
        double turnInput = driver1.getRightX();

        double forwardOutput = 0;
        double leftOutput = 0;
        double turnDeviateOutput = 0;

        forwardOutput = InputScaler.scaleInputHigh(forwardInput);
        leftOutput = InputScaler.scaleInputHigh(leftInput);
        turnDeviateOutput = InputScaler.scaleInputHigh(turnInput);

        double turnPower = 0;

        if(driver1.getButton(GamepadKeys.Button.A)) {
            if(camDeltaTime > 0.02){
                heading.setTargetHeading(heading.getHeading() -
                        (alliance == Alliance.BLUE?
                                apc.getBlueGoalAngle():
                                apc.getRedGoalAngle()));
            }
        }
        else{
            heading.deviateTargetHeading(turnDeviateOutput,deltaTime);
        }

        turnPower = -heading.calculateTurnPower();
        drive.driveFieldCentric(leftOutput,forwardOutput,turnPower//,0.00);
                ,heading.getHeading());

        if (driver1.getButton(GamepadKeys.Button.START) || driver1.gamepad.touchpad){
            heading.reset();
        }

        if(driver1.getTrigger(intakeTrigger) > 0 || driver1.getButton(intakeButton)){
            intake.correctIntake();
            intake.setTransferState(false);
            intake.setSpeed(1);
        }else if (driver1.getTrigger(outtakeTrigger) > 0||driver1.getButton(outtakeButton)){
            intake.outtake();
            intake.setTransferState(false);
            intake.setSpeed(1);
        }else if((driver1.getButton(transferButton) || driver1.getTrigger(transferTrigger)>0)&& !shooter.isBusy()){
            isTr = (stuckTime > 0.2);
            if(isTr) {
                intake.intake();
                intake.setSpeed(1.5);
                intake.setTransferState(true);
            }else{
                stuckTimerLong.reset();
                intake.outtake();
                intake.setTransferState(false);
                intake.setSpeed(1);
            }
        }
        else{
            intake.stop();
            intake.setTransferState(false);
            intake.setSpeed(1);
            if(isTr && !shooter.isBusy() && intake.isStuck())
                stuckTimer.reset();
        }
        if(stuckTimeLong > 4){
            stuckTimerLong.reset();
        }
        if(driver1.wasJustPressed(shooterButton) || driver1.wasJustPressed(GamepadKeys.Button.B)){
            if(shooter.getShoot())
                shooter.stop();
            else{
//                shooter.shoot();
                if(camDeltaTime > 0.02) {
                    if(alliance == Alliance.RED)
                        shooter.shoot(apc.getRedGoalDis(),alliance);
                    else if(alliance == Alliance.BLUE)
                        shooter.shoot(apc.getBlueGoalDis(),alliance);
                    cameraTimer.reset();
                }
            }
        }
        else{
            if(camDeltaTime > 0.02 && shooter.getShoot() && shooter.getTarget() != 0) {
                if(alliance == Alliance.RED)
                    shooter.shoot(apc.getRedGoalDis(),alliance);
                else if(alliance == Alliance.BLUE)
                    shooter.shoot(apc.getBlueGoalDis(),alliance);
                cameraTimer.reset();
            }
        }

        intake.update();
        shooter.update();
        telemetry.addData("x:",heading.getX());
        telemetry.addData("y:",heading.getY());
        telemetry.update();
    }

    @Override
    public void stop() {
        apc.close();
    }
}
