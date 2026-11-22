package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayList;

public class OpModeUtils {

    //OP MODE MEMBERS
    protected DcMotor frontRight;
    protected DcMotor frontLeft;
    protected DcMotor backRight;
    protected DcMotor backLeft;
    protected DcMotor intakeMotor;
    protected DcMotor pollenShooter;
    protected DcMotor nectarShooter;
    protected Servo pollenServo;
    protected Servo nectarServo;
    protected AprilTagWebcam webcam;
    protected IMU imu;
    protected DistanceSensor distanceSensor;


    //PIDs
    private final PIDController pollenPID;
    private final PIDController nectarPID;


    //CONSTANTS
    private final double POLLEN_SHOOTER_SPEED = 1330;
    private final double NECTAR_SHOOTER_SPEED = 1550; //this is guess, not real. must find
    private final double POLLEN_RELEASE_POSITION = 0.15;
    private final double POLLEN_STOPPER_POSITION = 0.375;
    private final double NECTAR_RELEASE_POSITION = 0.15; //make sure this is right
    private final double NECTAR_STOPPER_POSITION = 0.375; //make sure this is right
    private final double IMU_OFFSET = 5;


    //APRIL TAG STUFF
    private AllianceColor alliance;
    private final double APRIL_TAG_TARGET = 6;
    private final double APRIL_TAG_TOLERANCE = 2;
    private final double APRIL_TAG_KP = 0.02;
    private final double APRIL_TAG_KD = 0.15;
    private double aprilTagLastError = 0;
    private final ElapsedTime aprilTagTimer = new ElapsedTime();
    private int aprilTagSweepCycles = 0; //used to track sweeping back and forth
    private final int APRIL_TAG_SWEEP_MAX_CYCLES = 90; //how many loop cycles to sweep before turning the other way
    private int aprilTagSweepDirection = 1; //tracks which direction april tag sweep goes


    //VARIABLES
    private boolean stopAll = false;
    private double previousDistance;
    private boolean distanceSensorTriggered = false;
    private int distanceSensorCooldown = 0;



    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // START/END -----------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    //function as an init, sets up hardware and whatnot
    public OpModeUtils(HardwareMap hardwareMap, AllianceColor alliance) {
        // Define and Initialize Motors/Servos
        frontLeft = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRight = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeft = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRight = hardwareMap.get(DcMotor.class, "back_right_drive");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        pollenShooter = hardwareMap.get(DcMotor.class, "pollen_shooter");
        //nectarShooter = hardwareMap.get(DcMotor.class, "nectar_shooter");
        pollenServo = hardwareMap.get(Servo.class, "pollen_servo");
        //nectarServo = hardwareMap.get(Servo.class, "nectar_servo");
        distanceSensor = hardwareMap.get(DistanceSensor.class, "distance_sensor");
        previousDistance = distanceSensor.getDistance(DistanceUnit.INCH);

        //SET DIRECTION
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.REVERSE);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        pollenShooter.setDirection(DcMotor.Direction.FORWARD);
        //nectarShooter.setDirection(DcMotor.Direction.FORWARD);

        //SET MODE
        frontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //SET ZERO POWER BEHAVIOR
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        //nectarShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        this.pollenPID = new PIDController(pollenShooter, POLLEN_SHOOTER_SPEED);
        this.nectarPID = new PIDController(nectarShooter, NECTAR_SHOOTER_SPEED);

        //add dedicated tunes if needed
        //format: pid.tune(Kp, Kd, Kf)
        //won't need it for intake (doesn't have to be precise)
        //hopefully won't need it for shooters, but might

        webcam = new AprilTagWebcam(hardwareMap, alliance);
        this.alliance = alliance;

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.DOWN, RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD)));
        imu.resetYaw();    //wow ^ long
    }

    public void collapse() {
        stopAll = true;
        stopMoving();
        stopIntake();
        endPollenShooting();
        //endNectarShooting();
        blockPollenFlowToShooter();
        //blockNectarFlowToShooter();
    }



    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // MOVEMENT ------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    public void standardDrive(double forward, double strafe, double rotation, double speed) {
        if (stopAll) {return;}

        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotation), 1);
        double leftFrontMotorPower = (forward + strafe + rotation) / denominator;
        double leftBackMotorPower = (forward - strafe + rotation) / denominator; //maybe add more power via magic number
        double rightFrontMotorPower = (forward - strafe - rotation) / denominator;
        double rightBackMotorPower = (forward + strafe - rotation) / denominator; //maybe add more power via magic number

        frontLeft.setPower(leftFrontMotorPower * speed);
        backLeft.setPower(leftBackMotorPower * speed);
        frontRight.setPower(rightFrontMotorPower * speed);
        backRight.setPower(rightBackMotorPower * speed);
    }

    public void fieldCentricDrive(double forward, double strafe, double rotation, double speed) {
        if (stopAll) {return;}

        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS) - Math.toRadians(IMU_OFFSET);

        double rotStrafe = (strafe * Math.cos(heading)) + (forward * Math.sin(heading));
        double rotForward = (forward * Math.cos(heading)) - (strafe * Math.sin(heading));

        standardDrive(rotForward, rotStrafe, rotation, speed);
    }

    public void stopMoving() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
        backLeft.setPower(0);
    }

    public void resetImuYaw() {
        imu.resetYaw();
    }



    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // APRIL TAG -----------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    public void aprilTagDrive(double forward, double strafe, double speed) {
        if (stopAll) {return;}

        webcam.update();
        double rotate;

        //if we didn't find a tag, we should sweep back and forth to try and find it
        //still requires generally accurate rotation, but adds some lenience
        if (!webcam.validAprilTagFound()) {
            if (aprilTagSweepCycles == 0) {
                aprilTagSweepCycles = APRIL_TAG_SWEEP_MAX_CYCLES;
                aprilTagSweepDirection *= -1; //swap direction
            } else {
                aprilTagSweepCycles--;
            }

            standardDrive(forward, strafe, 0.3 * aprilTagSweepDirection, 0.3);
            return;
        }

        double error;

        try {
            error = APRIL_TAG_TARGET - webcam.getFirstValidTag().ftcPose.bearing;
        } catch (NullPointerException e) {
            error = APRIL_TAG_TARGET; //this shouldn't be needed, but it's not working without it so whatever
        }

        if (Math.abs(error) <= APRIL_TAG_TOLERANCE) {
            rotate = 0;
        } else {
            double pTerm = error * APRIL_TAG_KP;
            double dTerm = ((error - aprilTagLastError) / aprilTagTimer.seconds()) * APRIL_TAG_KD;

            rotate = Range.clip(pTerm + dTerm, -0.2, 0.2);
            rotate = -rotate;
        }

        //all vals are negative because "forward" for the april tag is shooter side
        standardDrive(-forward, -strafe, -rotate, speed);

        aprilTagLastError = error;
    }

    public void aprilTagLoop() {
        aprilTagTimer.reset();
    }

    public void resetAprilTagLastError() {
        aprilTagLastError = 0;
    }

    public AprilTagClusterDetection getTargetedAprilTag() {
        return webcam.getFirstValidTag();
    }

    public boolean aprilTagFound() {
        return webcam.aprilTagFound();
    }

    public boolean validTargetFound() {
        return webcam.validAprilTagFound();
    }

    public AprilTagClusterDetection getValidTag() {
        return webcam.getFirstValidTag();
    }

    public ArrayList<AprilTagDetection> getAllAprilTagDetections() {
        return webcam.getDetections();
    }

    public void updateWebcam() {
        webcam.update();
    }

    public boolean getIsAligned() {
        double error;

        try {
            error = APRIL_TAG_TARGET - webcam.getFirstValidTag().ftcPose.bearing;
        } catch (NullPointerException e) {
            error = APRIL_TAG_TARGET; //this shouldn't be needed, but it's not working without it so whatever
        }

        return error <= APRIL_TAG_TOLERANCE;
    }



    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // INTAKE --------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    public void intake() {
        if (stopAll) {return;}

        intakeMotor.setPower(0.4);
    }

    public void stopIntake() {
        intakeMotor.setPower(0);
    }

    public void emergencyEjectIntake(double time) {
        if (stopAll) {return;}

        intakeMotor.setPower(-(0.5 + time));
    }

    public boolean getHasDetectedBallIntake() {
        double distance = distanceSensor.getDistance(DistanceUnit.INCH);
        double delta = Math.abs(distance - previousDistance);
        previousDistance = distance;

        if (delta > 1 && !distanceSensorTriggered) {
            distanceSensorTriggered = true;
            distanceSensorCooldown = 11; //10 cycles (~0.333 sec), 1 will be removed this method call
        }

        if (distanceSensorTriggered) {
            distanceSensorCooldown--;
            if (distanceSensorCooldown == 0) {
                distanceSensorTriggered = false;
            }
        }

        return distanceSensorTriggered && (distanceSensorCooldown == 10);
    }



    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // POLLEN SHOOTING -----------------------------------------------------------------------------------------------------------------------------------------------------------------
    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    public void shootPollen() {
        if (stopAll) {return;}

        if (pollenPID.isStable() && !pollenPID.isCalculatingAverage()) {
            pollenPID.startAverageCalculation();
        }

        pollenPID.loop();
    }

    public void endPollenShooting() {
        if (pollenServo.getPosition() == POLLEN_STOPPER_POSITION) {
            pollenShooter.setPower(0);
            pollenPID.stopAverageCalculation();
        }
    }

    public void releasePollenFlowToShooter() {
        if (stopAll) {return;}

        pollenServo.setPosition(POLLEN_RELEASE_POSITION);
    }

    public void blockPollenFlowToShooter() {
        if (stopAll) {return;}

        pollenServo.setPosition(POLLEN_STOPPER_POSITION);
    }

    public void pollenMaxPowerMode(boolean on) {
        if (stopAll) {return;}

        if (on) {
            pollenPID.maxPowerMode();
        } else {
            pollenPID.resetDefaults();
        }
    }


    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // NECTAR SHOOTING -----------------------------------------------------------------------------------------------------------------------------------------------------------------
    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    public void shootNectar() {
        if (stopAll) {return;}

        nectarPID.loop();
    }

    public void endNectarShooting() {
        if (stopAll) {return;}

        if (nectarServo.getPosition() == NECTAR_STOPPER_POSITION) {
            nectarShooter.setPower(0);
        } else {
            nectarPID.loop();
        }
    }

    public void releaseNectarFlowToShooter() {
        if (stopAll) {return;}

        nectarServo.setPosition(NECTAR_RELEASE_POSITION);
    }

    public void blockNectarFlowToShooter() {
        if (stopAll) {return;}

        nectarServo.setPosition(NECTAR_STOPPER_POSITION);
    }

    public void nectarMaxPowerMode(boolean on) {
        if (stopAll) {return;}

        if (on) {
            nectarPID.maxPowerMode();
        } else {
            nectarPID.resetDefaults();
        }
    }



    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // GETTERS AND SETTERS -------------------------------------------------------------------------------------------------------------------------------------------------------------
    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    public double getPollenSpeed() {
        return pollenPID.getCurrentSpeed();
    }

    public double getNectarSpeed() {
        return nectarPID.getCurrentSpeed();
    }

    public double getPollenTargetSpeed() {
        return pollenPID.getTargetSpeed();
    }

    public double getNectarTargetSpeed() {
        return nectarPID.getTargetSpeed();
    }

    public double getPollenPower() {
        return pollenShooter.getPower();
    }

    public void changePollenSpeed(int amount) {
        pollenPID.changeTargetSpeed(pollenPID.getTargetSpeed() + amount);
    }

    public void changeNectarSpeed(int amount) {
        nectarPID.changeTargetSpeed(nectarPID.getTargetSpeed() + amount);
    }

    public float getCameraDecimation() {
        return webcam.getDecimation();
    }

    public void changeCameraDecimation(float amount) {
        webcam.changeDecimation(amount);
    }

    public boolean getPollenPIDStable() {
        return pollenPID.isStable();
    }

    public boolean getNectarPIDStable() {
        return nectarPID.isStable();
    }

    public void setAlliance(AllianceColor alliance) {
        this.alliance = alliance;
        webcam.changeAlliance(alliance);
    }

}
