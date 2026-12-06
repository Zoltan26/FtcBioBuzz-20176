package org.firstinspires.ftc.teamcode.TestingTeleops;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MainTeleops.RobotTeleopMecanum_Iterative;
import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.OpModeUtils;
import org.firstinspires.ftc.teamcode.utils.PIDController;

@TeleOp(name="Shooting Testing", group="Random Testing")
public class RobotTeleopShootingTesting extends OpMode {

    private OpModeUtils utils;
    private final AllianceColor alliance = AllianceColor.UNAFFILIATED;

    private boolean isPollenShooting = false;
    private double volleys = 0;
    private double mistakes = 0;
    private boolean spikeShow = false;
    private int spikeShowDelay = 0;
    private double spike = 0;

    @Override
    public void init() {
        utils = new OpModeUtils(hardwareMap, alliance);

        telemetry.setCaptionValueSeparator(": ");
        telemetry.addData(">", "Robot Ready.  Press START.");
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {

        if (gamepad1.leftBumperWasPressed() || gamepad1.rightBumperWasPressed()) {
            isPollenShooting = !isPollenShooting;
        }

        if (isPollenShooting) {
            utils.shootPollen();
        } else {
            utils.endPollenShooting();
        }

        /* shouldnt be needed
        if ((gamepad1.left_trigger_pressed || gamepad1.right_trigger_pressed) && isPollenShooting) {
            utils.releasePollenFlowToShooter();
        } else {
            utils.blockPollenFlowToShooter();
        }
         */

        if (gamepad1.yWasPressed()) {
            volleys++;
        }

        if (gamepad1.aWasPressed()) {
            mistakes++;
        }

        if (gamepad1.dpadUpWasPressed()) {
            utils.changePollenSpeed(10);
        }

        if (gamepad1.dpadDownWasPressed()) {
            utils.changePollenSpeed(-10);
        }

        double shotFired = volleys * 4;
        double accuracy = (shotFired - mistakes) / shotFired;
        double voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();

        if (utils.getPollenPIDErrorSpiked()) {
            spikeShow = true;
            spikeShowDelay = 10;
            spike = utils.getPollenPIDError();
        }

        spikeShowDelay = Range.clip(spikeShowDelay - 1, 0, 20);
        if (spikeShowDelay == 0) {
            spikeShow = false;
        }

        telemetry.addData("Power", utils.getPollenPower());
        telemetry.addData("Voltage", voltage);
        telemetry.addData("Target Speed", utils.getPollenTargetSpeed());
        telemetry.addData("Current Speed", utils.getPollenSpeed());
        telemetry.addLine();
        telemetry.addData("Error", utils.getPollenPIDError());
        telemetry.addData("Average Error", utils.getPollenPIDAverageError());
        telemetry.addData("Standard Deviation", utils.getPollenPIDStandardDeviation());
        telemetry.addData("Stable", utils.getPollenPIDStable());
        telemetry.addData("Stable Duration", utils.getPollenStableDuration());
        telemetry.addData("Error Spiked", spikeShow);
        telemetry.addData("Spike dura", spikeShowDelay);
        telemetry.addData("Spike", spike);
        telemetry.addLine();
        telemetry.addData("Shots", shotFired);
        telemetry.addData("Mistakes", mistakes);
        telemetry.addData("Accuracy %", "%.2f", accuracy * 100);
        telemetry.update();

    }

    // Code to run ONCE after the driver hits STOP
    @Override
    public void stop() {
        utils.collapse();
    }
}
