package org.firstinspires.ftc.teamcode.Autos.src;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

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

    //trying better move method. will be proportionally tuned
    public void PIDMove(double tiles) {
        int direction = -getDirection((int) tiles); //sign of tiles is direction, direction is backwards, shooter-side is "forward"
        utils.resetDriveDistance();
        boolean moveComplete = false;
        double targetDistance = Math.abs(tiles * 24) * direction; //get to inches (1 tile = 2 feet = 24 inches)
        double error;
        double speed;

        //temp values
        double Kp = 0.02083333;
        double Ks = 0.25;

        while (!moveComplete) {
            error = targetDistance - utils.getDriveDistance();
            speed = Range.clip(error * Kp + Ks, -1, 1);
            utils.standardDrive(direction, 0, 0, speed);
            if (Math.abs(error) < 1) {
                moveComplete = true;
            }
        }

        endMovement();
    }

    //trying better rotate method (same as move basically)
    public void PIDRotate(int targetDegrees) {
        int direction = -getDirection(targetDegrees); //sign of target is direction. IMUs are backwards (clockwise should be pos but is neg)
        utils.resetImuYaw();
        boolean moveComplete = false;
        double error;
        double speed;

        //temp values
        double Kp = 0.016666667;
        double Ks = 0.15;

        while (!moveComplete) {
            error = -targetDegrees - utils.getIMUYaw(); //IMUs are weird
            speed = Range.clip(error * Kp + Ks, -1, 1);
            utils.standardDrive(0, 0, direction, speed);
            if (Math.abs(error) < 1) {
                moveComplete = true;
            }
        }

        endMovement();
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

    private int getDirection(int direction) {
        //used to ensure direction is always either 1 or -1
        if (direction >= 0) {
            direction = 1;
        } else {
            direction = -1;
        }

        return direction;
    }

    private void endMovement() {
        utils.stopMoving();
        sleep(100);
    }
}
