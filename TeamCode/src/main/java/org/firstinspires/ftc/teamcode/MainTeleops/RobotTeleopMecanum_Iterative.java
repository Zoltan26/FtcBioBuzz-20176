/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.MainTeleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.OpModeUtils;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

public class RobotTeleopMecanum_Iterative extends OpMode {

    /* Declare OpMode members. */
    protected OpModeUtils utils; //motors and servos created in here

    /* Declare OpMode variables */
    protected boolean isPrecisionMode = false;
    protected boolean isIntaking = false;
    protected boolean isPollenShooting = false;
    protected boolean pollenMaxPower = false;
    protected boolean isSafetyMode = false;
    //protected boolean isNectarShooting = false;
    protected double normalDriveSpeed = 1.0;
    protected double precisionDriveSpeed = 0.15;
    protected boolean EMERGENCY = false;
    protected AllianceColor alliance = AllianceColor.UNAFFILIATED;
    protected ElapsedTime emergencyTimer = new ElapsedTime();

    protected boolean standardTelemetry = true;

    // Code to run ONCE when the driver hits INIT
    @Override
    public void init() {
        //setup hardware in utils
        utils = new OpModeUtils(hardwareMap, alliance);

        // Send telemetry message to signify robot waiting;
        telemetry.setCaptionValueSeparator(": ");
        telemetry.addData(">", "Robot Ready.  Press START.");
    }

    // Main thing that runs continuously
    @Override
    public void loop() {

        //MOVEMENT -------------------------------------------------------------------------------------------------------------
        isPrecisionMode = gamepad1.b;

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        double speed = isSafetyMode ? 0 : isPrecisionMode ? precisionDriveSpeed : normalDriveSpeed;

        if (gamepad1.a) {
            utils.aprilTagDrive(forward, strafe, rotate, speed);
        } else {
            utils.standardDrive(forward, strafe, rotate, speed);
            utils.resetAprilTagLastError();
        }

        utils.aprilTagLoop();



        //INTAKE ---------------------------------------------------------------------------------------------------------------
        if (gamepad1.xWasPressed()) {
            isIntaking = !isIntaking;
            if (!isIntaking) {
                utils.stopIntake();
            }
        }

        if (isIntaking && !EMERGENCY) {
            utils.intake();
        }

        if (gamepad1.y) {
            if (!EMERGENCY) {
                emergencyTimer.reset();
            }

            EMERGENCY = true;
            utils.emergencyEjectIntake(emergencyTimer.seconds() / 2);
        }

        if (EMERGENCY && !gamepad1.y) {
            if (!isIntaking) {
                utils.stopIntake();
            } else {
                utils.intake();
            }

            EMERGENCY = false;
        }


        //POLLEN SHOOTING ------------------------------------------------------------------------------------------------------
        if (gamepad1.leftBumperWasPressed() || gamepad1.rightBumperWasPressed()) {
            isPollenShooting = !isPollenShooting;
        }

        if (isPollenShooting) {
            utils.shootPollen();
        } else {
            utils.endPollenShooting();
        }

        if (gamepad1.left_trigger_pressed || gamepad1.right_trigger_pressed && isPollenShooting) {
            utils.releasePollenFlowToShooter();
        } else {
            utils.blockPollenFlowToShooter();
        }

        if (gamepad1.dpadDownWasPressed()) {
            pollenMaxPower = !pollenMaxPower;
            utils.pollenMaxPowerMode(pollenMaxPower);
        }

        //NECTAR SHOOTING --------------------------------------------------------------------------------------------------------
        /* not dealing with nectar for now
        if (gamepad1.rightBumperWasPressed()) {
            isNectarShooting = !isNectarShooting;
            if (isNectarShooting) {
                utils.startNectarShooting();
            }
        }

        if (isNectarShooting) {
            utils.shootNectar();
        }

        if (gamepad1.right_trigger_pressed) {
            utils.releaseNectarFlowToShooter();
        } else {
            utils.blockNectarFlowToShooter();
        }
         */


        //OTHER --------------------------------------------------------------------------------------------------------------
        /* ahhhhhhhhhhhh
        if (gamepad1.dpadDownWasPressed()) {
            utils.openFlowerDumper();
        } else {
            utils.closeFlowerDumper();
        }
         */


        //GAMEPAD 2 -----------------------------------------------------------------------------------------------------------
        if (gamepad2.dpadUpWasPressed()) {
            utils.changePollenSpeed(10);
        }

        if (gamepad2.dpadDownWasPressed()) {
            utils.changePollenSpeed(-10);
        }

        if (gamepad2.dpadRightWasPressed()) {
            utils.changeNectarSpeed(10);
        }

        if (gamepad2.dpadLeftWasPressed()) {
            utils.changeNectarSpeed(-10);
        }

        if (gamepad2.yWasPressed()) {
            utils.changeCameraDecimation(0.1f);
        }

        if (gamepad2.aWasPressed()) {
            utils.changeCameraDecimation(-0.1f);
        }

        if (gamepad2.bWasPressed()) {
            if (this.alliance == AllianceColor.BLUE) {
                this.alliance = AllianceColor.RED;
            } else if (this.alliance == AllianceColor.RED) {
                this.alliance = AllianceColor.BLUE;
            } else { //unaffiliated, sets to red, but can cycle
                this.alliance = AllianceColor.RED;
            }

            utils.setAlliance(alliance);
        }

        //TELEMETRY ------------------------------------------------------------------------------------------------------------
        if (gamepad1.dpadUpWasPressed()) {
            standardTelemetry = !standardTelemetry;
        }

        if (standardTelemetry) {
            standardTelemetry();
        } else {
            telemetryAprilTag();
        }
    }

    // Code to run ONCE after the driver hits STOP
    @Override
    public void stop() {
        utils.stopMoving();
        utils.stopIntake();
        utils.endPollenShooting();
        //utils.endNectarShooting();
        utils.blockPollenFlowToShooter();
        //utils.blockNectarFlowToShooter();
        //utils.closeFlowerDumper();
    }

    public void standardTelemetry() {
        telemetry.addLine("STANDARD TELEMETRY");

        if (utils.aprilTagFound()) {
            if (utils.validTargetFound()) {
                telemetry.addLine("April Tag: VALID");
            } else {
                telemetry.addLine("April Tag: FOUND");
            }
            telemetry.addData("April Tag: ", utils.getTargetedAprilTag());
        } else {
            telemetry.addLine("April Tag: NONE");
        }

        telemetry.addLine();
        telemetry.addData("Precision Mode", isPrecisionMode ? "TRUE" : "FALSE");
        telemetry.addData("Safety Mode", isSafetyMode ? "TRUE" : "FALSE");
        telemetry.addData("AprilTag Tracking", gamepad1.a ? "TRUE" : "FALSE");
        telemetry.addData("Alliance", alliance);
        telemetry.addLine();
        telemetry.addData("Camera Decimation", utils.getCameraDecimation());
        telemetry.addData("Pollen Target", utils.getPollenTargetSpeed());
        telemetry.addData("Pollen Max Power", pollenMaxPower);
        //telemetry.addData("Nectar Target", utils.getNectarTargetSpeed());
        telemetry.update();
    }

    private void telemetryAprilTag() {
        telemetry.addLine("APRIL TAG TELEMETRY");

        List<AprilTagDetection> currentDetections = utils.getAllAprilTagDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                if (singleDet.metadata != null) {
                    telemetry.addLine(String.format("\n==== (ID %d) %s", singleDet.id, singleDet.metadata.name));
                    telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                    telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                    telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                } else {
                    telemetry.addLine(String.format("\n==== (ID %d) Unknown", singleDet.id));
                    telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", singleDet.center.x, singleDet.center.y));
                }
            } else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                telemetry.addLine(String.format("\n==== Tag Cluster (%s)", clusterDet.metadata.name));
                telemetry.addLine(String.format("Percent tags found: %d", clusterDet.percentClusterFound));
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            } //end if statement
        } //end for loop
    } //end method
} //end class
