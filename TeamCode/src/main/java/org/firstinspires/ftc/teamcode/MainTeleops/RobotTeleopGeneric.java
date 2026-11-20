package org.firstinspires.ftc.teamcode.MainTeleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.AllianceColor;

@TeleOp(name="BioBuzz - Generic", group="Normal")
public class RobotTeleopGeneric extends RobotTeleopMecanum_Iterative {

    @Override
    public void init() {
        this.alliance = AllianceColor.UNAFFILIATED;
        this.isSafetyMode = true;
        super.init();
    }
}
