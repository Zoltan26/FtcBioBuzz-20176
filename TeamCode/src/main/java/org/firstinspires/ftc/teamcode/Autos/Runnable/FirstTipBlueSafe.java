
package org.firstinspires.ftc.teamcode.Autos.Runnable;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autos.src.FirstTipRiskyAuto;
import org.firstinspires.ftc.teamcode.Autos.src.FirstTipSafeAuto;
import org.firstinspires.ftc.teamcode.utils.AllianceColor;


/*
 * This OpMode illustrates the concept of driving a path based on encoder counts.
 * The code is structured as a LinearOpMode
 *
 * The code REQUIRES that you DO have encoders on the wheels,
 *   otherwise you would use: RobotAutoDriveByTime;
 *
 *  This code ALSO requires that the drive Motors have been configured such that a positive
 *  power command moves them forward, and causes the encoders to count UP.
 *
 *  The code is written using a method called: encoderDrive(speed, leftInches, rightInches, timeouts)
 *  that performs the actual movement.
 *  This method assumes that each movement is relative to the last stopping place.
 *  There are other ways to perform encoder based moves, but this method is probably the simplest.
 *  This code uses the RUN_TO_POSITION mode to enable the Motor controllers to generate the run profile
 *
 */

@Autonomous(name="First-Tip Blue Safe", group="Robot", preselectTeleOp = "BioBuzz - Blue Alliance")
public class FirstTipBlueSafe extends FirstTipSafeAuto {

    /* Declare OpMode members. */
    //done in utils

    @Override
    public void runOpMode() {
        this.alliance = AllianceColor.BLUE;
        super.runOpMode();
    }

}