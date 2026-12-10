package org.firstinspires.ftc.teamcode.TestingTeleops;

import android.annotation.SuppressLint;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.MainTeleops.RobotTeleopMecanum_Iterative;
import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.OpModeUtils;

@TeleOp(name="Random Testing", group="Random Testing")
public class RobotTeleopRandomTesting extends RobotTeleopMecanum_Iterative {

    //random testing, will vary depending on what needs it
    private OpModeUtils utils;

    private final double APRIL_TAG_TARGET = 10;
    private final double APRIL_TAG_TOLERANCE = 2;
    private final double APRIL_TAG_KP = 0.02;
    private final double APRIL_TAG_KD = 0.15;
    private double aprilTagLastError = 0;
    private final ElapsedTime aprilTagTimer = new ElapsedTime();
    private double imuTargetYaw = Double.NaN;
    private final double IMU_OFFSET = 5;
    private IMU imu;

    @Override
    public void init() {
        utils = new OpModeUtils(hardwareMap, AllianceColor.BLUE);
        //imu = hardwareMap.get(IMU.class, "imu");
        //imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.DOWN, RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD)));
        //imu.resetYaw();    //wow ^ long

        utils.resetDriveDistance();

        telemetry.addData(">", "Robot Ready.  Press START.");
    }


    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {

        if (gamepad1.a) {
            utils.shootPollen();
        } else {
            utils.endPollenShooting();
        }

        telemetry.addData("Target", utils.getPollenTargetSpeed());
        telemetry.addData("Current", utils.getPollenSpeed());
        telemetry.addData("Error", utils.getPollenPIDError());
        telemetry.addData("Average Error", utils.getPollenPIDAverageError());
        telemetry.addData("Stable", utils.getPollenPIDStable());
        telemetry.addData("Stable Duration", utils.getPollenStableDuration());
        telemetry.addData("Spike", utils.getPollenPIDErrorSpiked());

        /* testing stuff, this needs to be saved for later, dw about it
        //webcam stuff
        utils.updateWebcam();

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        //camera is opposite "forward" so yaw is 180 degrees of camera
        //that being said, we need to pretend like camera is forward for the sake of alignment
        double currentYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) - IMU_OFFSET;
        double error = imuTargetYaw - currentYaw;

        //if we find a tag, update IMU target, uses IMU to align
        if (utils.validTargetFound()) {
            //this may be wrong?
            try {
                //reminder that we are pretending forward is camera side even though it's not
                //thus the signs of tag target and bearing are flipped
                imuTargetYaw = currentYaw + APRIL_TAG_TARGET + utils.getValidTag().ftcPose.bearing;
            } catch (NullPointerException e) {
                //I have no idea why this is a problem, but it is, so here we go!
                imuTargetYaw = 0;
            }
        }

        if (gamepad1.dpadUpWasPressed()) {
            utils.changeCameraDecimation(0.1f);
        }

        if (gamepad1.dpadDownWasPressed()) {
            utils.changeCameraDecimation(-0.1f);
        }

        if (gamepad1.a) {
            if (!Double.isNaN(imuTargetYaw)) {
                if (Math.abs(error) <= APRIL_TAG_TOLERANCE) {
                    rotate = 0;
                } else {
                    double pTerm = error * APRIL_TAG_KP;
                    double dTerm = ((error - aprilTagLastError) / aprilTagTimer.seconds()) * APRIL_TAG_KD;

                    rotate = Range.clip(pTerm + dTerm, -0.2, 0.2);
                }

                //all vals are negative because "forward" for the april tag is shooter side
                utils.standardDrive(-forward, -strafe, -rotate, 1);
                aprilTagLastError = error;
            }
        } else {
            utils.standardDrive(forward, strafe, rotate, 1);
            utils.resetAprilTagLastError();
        }

        utils.resetAprilTagLoopTimer();

        //telem
        if (utils.aprilTagFound()) {
            if (utils.validTargetFound()) {
                telemetry.addLine("April Tag: VALID");
            } else {
                telemetry.addLine("April Tag: FOUND");
            }

            try {
                telemetry.addData("AT Info", utils.getTargetedAprilTag().metadata.name);
            } catch (NullPointerException e) {
                telemetry.addLine("AT Info: NPE CAUGHT");
            }
        } else {
            telemetry.addLine("April Tag: NONE");
            telemetry.addLine("AT Info: NONE");
        }

        telemetry.addData("Decimation", utils.getCameraDecimation());
        telemetry.addData("Target Yaw", imuTargetYaw);
        telemetry.addData("Current Yaw", currentYaw);
        telemetry.addData("Error", error);
        telemetry.update();
        */
    }


    // Code to run ONCE after the driver hits STOP
    @Override
    public void stop() {
        utils.collapse();
    }
}
