package org.firstinspires.ftc.teamcode.Autos.src;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.OpModeUtils;

public class GenericAuto extends LinearOpMode {

    protected OpModeUtils utils;
    protected AllianceColor alliance = AllianceColor.UNAFFILIATED;

    protected boolean tipDetSucceeded = false;

    @Override
    public void runOpMode() {
        //does nothing, this is to add useful methods all Autos can use
        //this is not meant to be run
    }

    public void move(int direction, double tiles) {
        direction = getDirection(direction);
        utils.resetDriveDistance();
        double targetDistance = ((tiles * 2) * 12) * direction; //get to feet, then inches, then factor in direction

        //sign of drive distance is expected to be flipped, as in "backwards" is positive distance, and "forwards" is negative
        //if target is negative, then drive distance should be positive. thus (tar + dis = 0) ideally
        while (Math.abs(targetDistance + utils.getDriveDistance()) > 1) { //one inch of tolerance
            utils.standardDrive(-direction, 0, 0, 0.6); //direction is flipped
        }

        utils.standardDrive(direction, 0, 0, 0.6);
        sleep(100); //quick reverse to reduce slipping/sliding forward

        endMovement();
    }

    public void rotate(int targetDegrees) {
        targetDegrees = -targetDegrees; //positive should be to the right (clockwise), but for an IMU it's left
        double direction = getDirection(targetDegrees);
        utils.resetImuYaw();

        while (Math.abs(targetDegrees - utils.getIMUYaw()) > 1) { //one degree tolerance
            utils.standardDrive(0, 0, -direction, 0.45);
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
        ElapsedTime timer = new ElapsedTime();
        tipDetSucceeded = true;

        while (!utils.validTargetFound()) {
            utils.updateWebcam();
            if (timer.seconds() > 20) {
                //tip not happening, go park
                tipDetSucceeded = false;
                break;
            }
        }
    }

    public void firePollenVolley() {
        ElapsedTime timer = new ElapsedTime();

        while (timer.seconds() < 5) {
            utils.shootPollen();
        }

        utils.endPollenShooting();
    }

    public void endMovement() {
        utils.stopMoving();
        sleep(100);
    }
}
