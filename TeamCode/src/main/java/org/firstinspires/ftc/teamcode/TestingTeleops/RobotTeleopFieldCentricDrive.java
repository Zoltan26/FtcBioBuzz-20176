package org.firstinspires.ftc.teamcode.TestingTeleops;

import static com.qualcomm.hardware.rev.RevHubOrientationOnRobot.xyzOrientation;

import android.annotation.SuppressLint;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.MainTeleops.RobotTeleopMecanum_Iterative;
import org.firstinspires.ftc.teamcode.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.utils.AprilTagWebcam;
import org.firstinspires.ftc.teamcode.utils.PIDController;

@TeleOp(name="Field Centric Drive Testing", group="Testing")
public class RobotTeleopFieldCentricDrive extends OpMode {

    private DcMotor frontRight;
    private DcMotor frontLeft;
    private DcMotor backRight;
    private DcMotor backLeft;
    private IMU imu;


    @Override
    public void init() {
        // Define and Initialize Motors/Servos
        frontLeft = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRight = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeft = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRight = hardwareMap.get(DcMotor.class, "back_right_drive");

        //SET DIRECTION
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.REVERSE);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.FORWARD);

        //SET MODE
        frontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //SET ZERO POWER BEHAVIOR
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.get(IMU.class, "imu");
        //double xRotation = 0;  // points towards I2C ports
        //double yRotation = 180;  // points towards USB port
        //double zRotation = 180;  // points up through logo

        //Orientation hubRotation = xyzOrientation(xRotation, yRotation, zRotation);
        RevHubOrientationOnRobot test = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.DOWN, RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD);

        // Now initialize the IMU with this mounting orientation
        //RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(hubRotation);
        //use test to see if it works, otherwise, use the annoying route
        imu.initialize(new IMU.Parameters(test));
        imu.resetYaw();

        telemetry.addData(">", "Robot Ready.  Press START.");
    }


    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {

        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

        if (gamepad1.aWasPressed()) {
            imu.resetYaw();
        }

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotation = gamepad1.right_stick_x;

        double rotStrafe = (strafe * Math.cos(heading)) + (forward * Math.sin(heading));
        double rotForward = (forward * Math.cos(heading)) - (strafe * Math.sin(heading));

        double denominator = Math.max(Math.abs(rotForward) + Math.abs(rotStrafe) + Math.abs(rotation), 1);
        double leftFrontMotorPower = (rotForward + rotStrafe + rotation) / denominator;
        double leftBackMotorPower = (rotForward - rotStrafe + rotation) / denominator; //maybe add more power via magic number
        double rightFrontMotorPower = (rotForward - rotStrafe - rotation) / denominator;
        double rightBackMotorPower = (rotForward + rotStrafe - rotation) / denominator; //maybe add more power via magic number

        frontLeft.setPower(leftFrontMotorPower);
        backLeft.setPower(leftBackMotorPower);
        frontRight.setPower(rightFrontMotorPower);
        backRight.setPower(rightBackMotorPower);

        telemetry.addData("Yaw", imu.getRobotYawPitchRollAngles().getYaw());
        telemetry.addData("Forward", forward);
        telemetry.addData("Rot Forward", rotForward);
        telemetry.addData("Strafe", strafe);
        telemetry.addData("Rot Strafe", rotStrafe);

    }


    // Code to run ONCE after the driver hits STOP
    @Override
    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
}
