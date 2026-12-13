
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

        telemetry.addData("Distance 0", utils.getDriveDistance());
        telemetry.addData("Heading 0", utils.getIMUYaw());
        telemetry.addLine();

        PIDMove(2);
        telemetry.addData("Distance 1", utils.getDriveDistance());
        telemetry.addData("Heading 1", utils.getIMUYaw());
        telemetry.addLine();

        PIDRotate(90);
        telemetry.addData("Distance 2", utils.getDriveDistance());
        telemetry.addData("Heading 2", utils.getIMUYaw());
        telemetry.addLine();

        PIDMove(-2);
        telemetry.addData("Distance 3", utils.getDriveDistance());
        telemetry.addData("Heading 3", utils.getIMUYaw());
        telemetry.addLine();

        PIDRotate(-90);
        telemetry.addData("Distance 4", utils.getDriveDistance());
        telemetry.addData("Heading 4", utils.getIMUYaw());

        telemetry.update();
        sleep(50000);  //natural auto timer will end before this does, just gives time to read telemetry output
    }

}