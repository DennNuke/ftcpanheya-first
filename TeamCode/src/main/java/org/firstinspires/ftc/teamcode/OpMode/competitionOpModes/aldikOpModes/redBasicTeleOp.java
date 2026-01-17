package org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.aldikOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.BasicOpMode;
import org.firstinspires.ftc.teamcode.config.utils.Alliance;


@Disabled
@TeleOp(name="Redddd",group = "111")
public class redBasicTeleOp extends BasicOpMode {
    @Override
    public void prestart(){
        alliance = Alliance.RED;
    }
}
