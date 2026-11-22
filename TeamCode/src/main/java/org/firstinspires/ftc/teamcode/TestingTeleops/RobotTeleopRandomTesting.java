package org.firstinspires.ftc.teamcode.TestingTeleops;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.MainTeleops.RobotTeleopMecanum_Iterative;
import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.OpModeUtils;
import org.firstinspires.ftc.teamcode.utils.PIDController;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

@TeleOp(name="Random Testing", group="Random Testing")
public class RobotTeleopRandomTesting extends RobotTeleopMecanum_Iterative {

    //random testing, will vary depending on what needs it
    private OpModeUtils utils;

    private final double APRIL_TAG_TARGET = -9;
    private final double APRIL_TAG_TOLERANCE = 1.5;
    private final double APRIL_TAG_KP = 0.04;
    private final double APRIL_TAG_KD = 0.15;
    private double aprilTagLastError = 0;
    private final ElapsedTime aprilTagTimer = new ElapsedTime();
    private int aprilTagSweepCycles = 0; //used to track sweeping back and forth
    private final int APRIL_TAG_SWEEP_MAX_CYCLES = 100; //how many loop cycles to sweep before turning the other way
    private int aprilTagSweepDirection = 1; //tracks which direction april tag sweep goes


    @Override
    public void init() {
        utils = new OpModeUtils(hardwareMap, AllianceColor.BLUE);

        telemetry.addData(">", "Robot Ready.  Press START.");
    }


    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        utils.updateWebcam();

        if (gamepad1.dpadUpWasPressed()) {
            utils.changeCameraDecimation(0.1f);
        }

        if (gamepad1.dpadDownWasPressed()) {
            utils.changeCameraDecimation(-0.1f);
        }

        if (gamepad1.a) {
            telemetry.addLine("APRIL TAG ALIGNMENT");
            AprilTagClusterDetection tagClusterFound = utils.getTargetedAprilTag(); //returns the valid tag that was found

            /*
            //if we didn't find a tag, we should sweep back and forth to try and find it
            //still requires generally accurate rotation, but adds some lenience
            if (!utils.validTargetFound()) {
                if (aprilTagSweepCycles == 0) {
                    aprilTagSweepCycles = APRIL_TAG_SWEEP_MAX_CYCLES;
                    aprilTagSweepDirection *= -1; //swap direction
                } else {
                    aprilTagSweepCycles--;
                }

                utils.standardDrive(forward, strafe, 0.5 * aprilTagSweepDirection, 0.4);
            */
            if (tagClusterFound == null) {
                telemetry.addLine("TARGET NOT FOUND");
                utils.standardDrive(forward, strafe, rotate, 1);
            } else {
                double error;

                try {
                    error = APRIL_TAG_TARGET - tagClusterFound.ftcPose.bearing;
                } catch (NullPointerException e) {
                    error = APRIL_TAG_TARGET; //this shouldn't be needed, but I don't know, whatever
                }

                if (Math.abs(error) <= APRIL_TAG_TOLERANCE) {
                    rotate = 0;
                } else {
                    double pTerm = error * APRIL_TAG_KP;
                    double dTerm = ((error - aprilTagLastError) / aprilTagTimer.seconds()) * APRIL_TAG_KD;

                    rotate = Range.clip(pTerm + dTerm, -0.25, 0.25);
                    rotate = -rotate;
                }

                //all vals are negative because "forward" for the april tag is shooter side
                utils.standardDrive(-forward, -strafe, -rotate, 1);

                aprilTagLastError = error;

                telemetry.addData("Target", tagClusterFound.metadata.name);
                telemetry.addData("Bearing", tagClusterFound.ftcPose.bearing);
                telemetry.addData("Error", error);
                telemetry.addData("Rotation", rotate);
            }

        } else {
            utils.standardDrive(forward, strafe, rotate, 1);
            aprilTagLastError = 0;
            telemetry.addLine("normal drive");
            telemetry.addData("Tag found", utils.validTargetFound());
        }

        aprilTagTimer.reset();

        telemetry.addData("Decimation", utils.getCameraDecimation());
        telemetry.update();
    }


    // Code to run ONCE after the driver hits STOP
    @Override
    public void stop() {
        utils.collapse();
    }
}
