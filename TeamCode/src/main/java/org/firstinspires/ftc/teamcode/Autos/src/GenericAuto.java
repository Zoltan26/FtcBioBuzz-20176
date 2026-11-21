package org.firstinspires.ftc.teamcode.Autos.src;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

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

    public void rotate(int direction, int degrees) {
        direction = getDirection(direction);

        utils.standardDrive(0, 0, 0.4 * direction, 0.3);
        sleep((long) 16 * degrees);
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
}
