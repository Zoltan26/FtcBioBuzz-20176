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

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.AprilTagStatus;
import org.firstinspires.ftc.teamcode.utils.OpModeUtils;

//@TeleOp(name = "BioBuzz Main Teleop", group = "Normal")
public class RobotTeleopMecanum_Iterative extends OpMode {

    /* Declare OpMode members. */
    protected OpModeUtils utils; //motors and servos created in here

    /* Declare OpMode variables */
    protected boolean isIntaking = false;
    protected boolean isPollenShooting = false;
    protected boolean pollenMaxPower = false;
    protected boolean isSafetyMode = false;
    protected boolean isFieldCentric = false;
    //protected boolean isNectarShooting = false;
    protected boolean isEjectingIntake = false;
    protected int ballsStored = 0;
    protected int endIntakeTimer = 0;
    protected boolean disableIntake = false;
    protected ElapsedTime emergencyTimer = new ElapsedTime();
    protected AllianceColor alliance = AllianceColor.UNAFFILIATED;
    protected AprilTagStatus aprilTagStatus = AprilTagStatus.NONE;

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
        //update ONLY once per loop
        utils.updateWebcam();
        updateAprilTagStatus();

        //MOVEMENT -------------------------------------------------------------------------------------------------------------
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        double speed = 1 - (gamepad1.right_trigger * 0.85);

        if (gamepad1.xWasPressed()) {
            isFieldCentric = !isFieldCentric;
        }

        if (gamepad1.yWasPressed()) {
            utils.resetImuYaw();
        }

        utils.aprilTagUpdate(); //must happen even if not aligning
        if (!isSafetyMode) {
            if (gamepad1.a && aprilTagAlignable()) {
                utils.aprilTagDrive(forward, strafe, speed);
            } else {
                if (isFieldCentric) {
                    utils.fieldCentricDrive(forward, strafe, rotate, speed);
                } else {
                    utils.standardDrive(forward, strafe, rotate, speed);
                }

                utils.resetAprilTagLastError();
            }
        }

        utils.resetAprilTagLoopTimer();


        //INTAKE ---------------------------------------------------------------------------------------------------------------
        if (utils.getHasDetectedBallIntake()) {
            //if balls stored is 4 then don't auto stop it because something went wrong which means balls isn't actually 4
            if (ballsStored != 4) {
                if (isEjectingIntake) {
                    ballsStored--;
                } else {
                    ballsStored++;
                    ballsStored = Range.clip(ballsStored, 0, 4);
                    if (ballsStored == 4) {
                        endIntakeTimer = 8;
                        disableIntake = true;
                    }
                }
            }
        }

        //when we intake the last ball, stop it immediately (after short delay to get ball over the ramp)
        if (endIntakeTimer > 0) {
            endIntakeTimer--;
            utils.intake(); //get the last ball fully in
            if (endIntakeTimer == 0) { //when done
                isIntaking = false;
                disableIntake = false;
                if (!isEjectingIntake) {  //only stop it if not reversing
                    utils.stopIntake();
                }
            }
        }

        //toggle intake
        if (gamepad2.xWasPressed() && !disableIntake) {
            isIntaking = !isIntaking;
            if (!isIntaking) {
                utils.stopIntake();
            }
        }

        //intake
        if (isIntaking && !isEjectingIntake && !disableIntake) {
            if (gamepad2.a) {
                utils.maxPowerIntake();
            } else {
                utils.intake();
            }
        }

        //max power even if normal is off
        if (gamepad2.a && !disableIntake) {
            utils.maxPowerIntake();
        }

        //if y is being held, eject
        if (gamepad2.y && !disableIntake) {
            if (!isEjectingIntake) {
                emergencyTimer.reset();
            }

            isEjectingIntake = true;
            utils.emergencyEjectIntake(emergencyTimer.seconds());
        }

        //reset eject when y is released
        if (isEjectingIntake && !gamepad2.y) {
            if (!isIntaking) {
                utils.stopIntake();
            } else {
                utils.intake();
            }

            isEjectingIntake = false;
        }


        //POLLEN SHOOTING ------------------------------------------------------------------------------------------------------
        if (gamepad2.rightBumperWasPressed()) {
            isPollenShooting = !isPollenShooting;
        }

        //ball went through
        if (utils.getPollenPIDErrorSpiked()) {
            ballsStored = Range.clip(ballsStored - 1, 0, 4);
            disableIntake = false;
        }

        if (isPollenShooting) {
            utils.shootPollen();
        } else {
            utils.endPollenShooting();
        }

        if (gamepad2.rightTriggerWasPressed()) {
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


        //TWEAK VALUES ----------------------------------------------------------------------------------------------------------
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

        if (gamepad1.dpadUpWasPressed()) {
            utils.changeCameraDecimation(0.1f);
        }

        if (gamepad1.dpadDownWasPressed()) {
            utils.changeCameraDecimation(-0.1f);
        }

        if (gamepad1.dpadLeftWasPressed()) {
            ballsStored = Range.clip(ballsStored - 1, 0, 4);
            if (ballsStored == 3) {
                endIntakeTimer = 0;
                disableIntake = false;
            }
        }

        if (gamepad1.dpadRightWasPressed()) {
            ballsStored = Range.clip(ballsStored + 1, 0, 4);
            if (ballsStored == 4) {
                isIntaking = false;
                isEjectingIntake = false;
            }
        }


        //TELEMETRY ------------------------------------------------------------------------------------------------------------
        standardTelemetry();
    }

    // Code to run ONCE after the driver hits STOP
    @Override
    public void stop() {
        utils.collapse();
    }

    @SuppressLint("DefaultLocale")
    public void standardTelemetry() {
        telemetry.addData("April Tag Status", aprilTagStatus);
        telemetry.addData("Last Det Timer", utils.getLastAprilTagDetectionTime());
        telemetry.addLine();
        telemetry.addData("Field Centric", isFieldCentric ? "TRUE" : "FALSE");
        telemetry.addData("Precision Mode", gamepad1.right_trigger > 0.2 ? "TRUE" : "FALSE");
        telemetry.addData("Pollen Max Power", pollenMaxPower ? "TRUE" : "FALSE");
        telemetry.addData("Balls Stored", ballsStored);
        telemetry.addData("Camera Decimation", utils.getCameraDecimation());
        telemetry.addLine();
        telemetry.addData("Pollen Trg/Cur", String.format("%.0f - %.0f", utils.getPollenTargetSpeed(), utils.getPollenSpeed()));
        telemetry.addData("Pollen Stable/Time", String.format("%b - %.2f", utils.getPollenPIDStable(), utils.getPollenStableDuration()));
        telemetry.addData("Pollen Power", utils.getPollenPower());
        telemetry.update();
    }

    public void updateAprilTagStatus() {
        if (utils.getIsAligned()) {
            aprilTagStatus = AprilTagStatus.ALIGNED;
        } else if (utils.validTargetFound()) {
            aprilTagStatus = AprilTagStatus.TARGETABLE;
        } else if (utils.recentDetection()){
            aprilTagStatus = AprilTagStatus.AVAILABLE;
        } else {
            aprilTagStatus = AprilTagStatus.NONE;
        }
    }

    public boolean aprilTagAlignable() {
        return aprilTagStatus == AprilTagStatus.AVAILABLE || aprilTagStatus == AprilTagStatus.TARGETABLE;
    }

}
