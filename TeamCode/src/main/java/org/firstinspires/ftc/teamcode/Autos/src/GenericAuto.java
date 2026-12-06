package org.firstinspires.ftc.teamcode.Autos.src;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.OpModeUtils;

public class GenericAuto extends LinearOpMode {

    protected OpModeUtils utils;
    protected AllianceColor alliance = AllianceColor.UNAFFILIATED;

    @Override
    public void runOpMode() {
        //does nothing, this is to add useful methods all Autos can use
        //this is not meant to be run
    }

    public void move(int direction, double distanceFeet) {
        direction = getDirection(direction);
        utils.resetDriveDistance();
        double targetDistance = distanceFeet * 12 * direction; //get to inches, and sign

        //sign of drive distance is expected to be flipped, as in "backwards" is positive distance, and "forwards" is negative
        while (targetDistance - utils.getDriveDistance() > 0.25) {
            utils.standardDrive(-direction, 0, 0, 0.3);
        }

        endMovement();
    }

    public void rotate(int direction, int degrees) {
        direction = getDirection(direction);
        utils.resetImuYaw();
        double targetYaw = -direction * degrees;

        while (Math.abs(targetYaw - utils.getIMUYaw()) > 0.5) {
            utils.standardDrive(0, 0, direction, 0.3);
        }

        endMovement();
    }

    private int getDirection(int direction) {
        //used to ensure direction is always either 1 or -1
        if (direction >= 0) {
            direction = 1;
        } else {
            direction = -1;
        }

        return direction;
    }

    public void waitForTipDetection() {
        while (!utils.validTargetFound()) {
            utils.updateWebcam();
        }
    }

    public void firePollenVolley() {
        ElapsedTime timer = new ElapsedTime();

        while (timer.seconds() < 4) {
            utils.shootPollen();
        }

        utils.endPollenShooting();
    }

    public void endMovement() {
        utils.stopMoving();
        sleep(100);
    }
}
