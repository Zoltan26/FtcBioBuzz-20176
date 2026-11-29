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

    public void move(int direction, double tiles) {
        direction = getDirection(direction);

        //takes time to accelerate
        if (tiles >= 1) {
            utils.standardDrive(direction, 0, 0, 0.3);
            sleep(700);
        } else {
            utils.standardDrive(direction, 0, 0, 0.3);
            sleep(Math.round(350 * tiles));
            utils.stopMoving();
            sleep(250);
            return;
        }

        //first part it to accelerate and cover 1 tile
        //afterward, it's at speed and so time to cover a tile will be less
        utils.standardDrive(direction, 0, 0, 0.3);
        sleep(Math.round(350 * (tiles - 1)));
        utils.stopMoving();
        sleep(250);
    }

    public void moveVector(double forward, double strafe, double tiles) {
        //takes time to accelerate
        if (tiles >= 1) {
            utils.standardDrive(forward, strafe, 0, 0.3);
            sleep(700);
        } else {
            utils.standardDrive(forward, strafe, 0, 0.3);
            sleep(Math.round(350 * tiles));
            utils.stopMoving();
            sleep(250);
            return;
        }

        //first part it to accelerate and cover 1 tile
        //afterward, it's at speed and so time to cover a tile will be less
        utils.standardDrive(forward, strafe, 0, 0.3);
        sleep(Math.round(350 * (tiles - 1)));
        utils.stopMoving();
        sleep(250);
    }

    public void rotate(int direction, int degrees) {
        direction = getDirection(direction);
        double targetYaw = utils.getIMUYaw() + (-direction * degrees);

        while (!targetYawTolerance(targetYaw, utils.getIMUYaw())) {
            utils.standardDrive(0, 0, 0.1 * direction, 0.3);
        }

        utils.stopMoving();
        sleep(250);
    }

    private int getDirection(int direction) {
        //used to ensure direction is always either 1 or -1
        if (direction > 0) {
            direction = 1;
        } else {
            direction = -1;
        }

        return direction;
    }

    private boolean targetYawTolerance(double target, double current) {
        return Math.abs(target - current) <= 2.5;
    }

    public void waitForTipDetection() {
        while (!utils.validTargetFound()) {
            utils.updateWebcam();
        }
    }

    public void firePollenVolley() {
        ElapsedTime timer = new ElapsedTime();

        do {
            utils.shootPollen();
        } while (utils.getPollenPIDStable());  //WHAT????????

        timer.reset();
        while (timer.seconds() < 3) {
            utils.shootPollen();
            utils.releasePollenFlowToShooter();
        }

        timer.reset();
        while (timer.seconds() < 0.75) {
            utils.blockPollenFlowToShooter();
        }

        utils.endPollenShooting();
    }
}
