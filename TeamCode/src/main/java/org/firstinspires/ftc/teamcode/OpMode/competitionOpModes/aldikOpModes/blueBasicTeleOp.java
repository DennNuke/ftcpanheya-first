package org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.aldikOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.OpMode.competitionOpModes.BasicOpMode;
import org.firstinspires.ftc.teamcode.config.utils.Alliance;

@Disabled
@TeleOp(name="Blueyyyyyy",group = "111")
public class blueBasicTeleOp extends BasicOpMode {
    @Override
    public void prestart(){
        alliance = Alliance.BLUE;
    }
}
