
package org.firstinspires.ftc.teamcode.Autos.src;

import com.qualcomm.robotcore.util.ElapsedTime;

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

public class FirstTipAuto extends GenericAuto {

    /* Declare OpMode members. */
    //done in utils

    @Override
    public void runOpMode() {

        // Define and Initialize Motors/Servos ---------------------------------------------------------------------------------------------------
        utils = new OpModeUtils(hardwareMap, alliance); //deals with hardware
        waitForStart(); //wait until driver hits "Start"
        ElapsedTime timer = new ElapsedTime(); //starts counting from "start" NOT "init"

        // Step through each leg of the path -----------------------------------------------------------------------------------------------------
        firePollenVolley();

        //get off the wall
        utils.standardDrive(-1, 0, 0, 0.2);
        sleep(100);

        move(-1, 0.8);
        rotate(-1, 90);
        move(-1, 1.1);
        rotate(1, 90);
        move(-1, 4.2);
        rotate(-1, 90);
        move(-1, 1);
        rotate(1, 180); //orient for field-centric
        utils.stopMoving();

        // Finish --------------------------------------------------------------------------------------------------------------------------------
        telemetry.addData("Path Complete", "");
        telemetry.update();
        sleep(1000);  // pause to display final telemetry message.
    }


}