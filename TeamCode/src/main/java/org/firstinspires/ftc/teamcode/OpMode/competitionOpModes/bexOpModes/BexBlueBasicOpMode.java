package org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.bexOpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.BasicOpMode;
import org.firstinspires.ftc.teamcode.config.utils.Alliance;

@TeleOp(name = "Bex Blue",group = "112")
public class BexBlueBasicOpMode extends BasicOpMode {
    @Override
    public void prestart(){
        alliance = Alliance.BLUE;
    }
    @Override
    public void buttonInit(){
        intakeButton = GamepadKeys.Button.RIGHT_BUMPER;
        intakeTrigger = null;

        outtakeButton = null;
        outtakeTrigger = GamepadKeys.Trigger.RIGHT_TRIGGER;

        transferButton = null;
        transferTrigger = GamepadKeys.Trigger.LEFT_TRIGGER;

        shooterButton = GamepadKeys.Button.LEFT_BUMPER;
        shooterTrigger = null;
    }
}
