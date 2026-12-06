
package org.firstinspires.ftc.teamcode.Autos.src;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.OpModeUtils;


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

@Autonomous(name="Path Testing", group="Testing")
public class PathTesting extends GenericAuto {

    /* Declare OpMode members. */
    //done in utils

    @Override
    public void runOpMode() {
        utils = new OpModeUtils(hardwareMap, AllianceColor.UNAFFILIATED);
        waitForStart();
        //start testing stuff from here -------------------------------------------------------------------------------------------------------------------------------

        telemetry.addData("Start heading", utils.getIMUYaw());
        telemetry.addData("Start distance", utils.getDriveDistance());

        //should go forward 2 tiles, rotate 90, go forward 1.5 tiles, rotate back


        //2 feet = 1 tile
        move(1, 4);
        telemetry.addData("Distance 1", utils.getDriveDistance());

        rotate(-1, 90);
        telemetry.addData("Heading 1", utils.getIMUYaw());

        move(-1, 3);
        telemetry.addData("Distance 2", utils.getDriveDistance());

        rotate(1, 90);
        telemetry.addData("Heading 2", utils.getIMUYaw());

        telemetry.update();
        sleep(1000);
    }

}