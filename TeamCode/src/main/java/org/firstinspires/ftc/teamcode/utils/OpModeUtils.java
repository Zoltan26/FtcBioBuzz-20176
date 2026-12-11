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

    //diam = 4 inches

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
    protected final double POLLEN_SHOOTER_SPEED = 1350;
    protected final double NECTAR_SHOOTER_SPEED = 1550; //this is guess, not real. must find
    protected final double POLLEN_RELEASE_POSITION = 0.15;
    protected final double POLLEN_STOPPER_POSITION = 0.375;
    protected final double NECTAR_RELEASE_POSITION = 0.15; //make sure this is right
    protected final double NECTAR_STOPPER_POSITION = 0.375; //make sure this is right
    protected final double IMU_OFFSET = 5;
    protected final double DRIVE_MOTOR_COUNTS_PER_REVOLUTION = 480; //normally 1440, but 3:1 gear ratio
    protected final double DRIVE_WHEEL_DIAMETER_INCHES = 4;
    protected final double DRIVE_WHEEL_CIRCUMFERENCE_INCHES = DRIVE_WHEEL_DIAMETER_INCHES * Math.PI;


    //APRIL TAG STUFF
    private AllianceColor alliance; //currently not used, but will be when we do stuff (like nectar color det or smth)
    protected final double APRIL_TAG_TARGET = 10;
    protected final double APRIL_TAG_TOLERANCE = 2;
    protected final double APRIL_TAG_KP = 0.02;
    protected final double APRIL_TAG_KD = 0.15;
    protected double aprilTagLastError = 0;
    protected final ElapsedTime aprilTagTimer = new ElapsedTime();
    protected double imuTargetYaw = Double.NaN;
    protected double aprilTagError = 0;
    protected ElapsedTime lastDetectionTimer = new ElapsedTime();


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
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        pollenShooter.setDirection(DcMotor.Direction.FORWARD);
        //nectarShooter.setDirection(DcMotor.Direction.FORWARD);

        //SET MODE
        frontLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //nectarShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

        this.pollenPID = new PIDController(pollenShooter, hardwareMap, POLLEN_SHOOTER_SPEED);
        this.nectarPID = new PIDController(nectarShooter, hardwareMap, NECTAR_SHOOTER_SPEED);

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
        if (Double.isNaN(imuTargetYaw)) {return;} //we have never seen an april tag
        if (!recentDetection()) {return;} //didn't find the tag recently enough

        double rotate;

        if (Math.abs(aprilTagError) <= APRIL_TAG_TOLERANCE) {
            rotate = 0;
        } else {
            double pTerm = aprilTagError * APRIL_TAG_KP;
            double dTerm = ((aprilTagError - aprilTagLastError) / aprilTagTimer.seconds()) * APRIL_TAG_KD;

            rotate = Range.clip(pTerm + dTerm, -0.3, 0.3);
        }

        //all vals are negative because "forward" for the april tag is shooter side
        standardDrive(-forward, -strafe, rotate, speed);
        aprilTagLastError = aprilTagError;
        lastDetectionTimer.reset(); //needed so alignment doesn't become unavailable during alignment
    }

    public void resetAprilTagLoopTimer() {
        aprilTagTimer.reset();
    }

    public void aprilTagUpdate() {
        //camera is opposite "forward" so yaw is 180 degrees of camera
        //that being said, we need to pretend like camera is forward for the sake of alignment
        double currentYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) - IMU_OFFSET;
        aprilTagError = imuTargetYaw - currentYaw;

        if (validTargetFound()) {
            try {
                imuTargetYaw = currentYaw + APRIL_TAG_TARGET + getValidTag().ftcPose.bearing;
            } catch (NullPointerException e) {
                //I have no idea why this is a problem, but it is, so here we go!
                imuTargetYaw = 0;
            }

            //tracks time since last detection
            //used to judge if alignment will work or not
            lastDetectionTimer.reset();
        }
    }

    public void resetAprilTagLastError() {
        aprilTagLastError = 0;
    }

    public boolean validTargetFound() {
        return webcam.validAprilTagFound();
    }

    public AprilTagClusterDetection getValidTag() {
        return webcam.getFirstValidTag();
    }

    public void updateWebcam() {
        webcam.update();
    }

    public boolean getIsAligned() {
        return Math.abs(aprilTagError) <= APRIL_TAG_TOLERANCE;
    }

    public boolean recentDetection() {
        return lastDetectionTimer.seconds() <= 5;
    }

    public double getLastAprilTagDetectionTime() {
        return lastDetectionTimer.seconds();
    }

    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // INTAKE --------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    // ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    public void intake() {
        if (stopAll) {return;}

        intakeMotor.setPower(0.4);
    }

    public void maxPowerIntake() {
        if (stopAll) {return;}

        intakeMotor.setPower(1);
    }

    public void stopIntake() {
        intakeMotor.setPower(0);
    }

    public void emergencyEjectIntake(double time) {
        if (stopAll) {return;}

        //doncha just love magic numbers :)
        intakeMotor.setPower(-(0.4 + time * 0.6));
    }

    public boolean getHasDetectedBallIntake() {
        double distance = distanceSensor.getDistance(DistanceUnit.INCH);
        double delta = distance - previousDistance;
        previousDistance = distance;

        if (Math.abs(delta) > 1 && !distanceSensorTriggered) {
            distanceSensorTriggered = true;
            distanceSensorCooldown = 11;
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

        //block immediately after every shot to make sure the next is better
        if (pollenPID.getErrorSpike()) {
            blockPollenFlowToShooter();
        } else if (pollenPID.isStable() && getPollenStableDuration() > 0.2) {
            releasePollenFlowToShooter();
        } else {
            blockPollenFlowToShooter();
        }
    }

    public void endPollenShooting() {
        pollenShooter.setPower(0);
        pollenPID.stopAverageCalculation();
        blockPollenFlowToShooter();
    }

    public void releasePollenFlowToShooter() {
        if (stopAll) {return;}
        if (!getPollenPIDStable()) {return;}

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

    public double getPollenTargetSpeed() {
        return pollenPID.getTargetSpeed();
    }

    public double getPollenPower() {
        return pollenShooter.getPower();
    }

    public boolean getPollenPIDStable() {
        return pollenPID.isStable();
    }

    public double getPollenPIDError() {
        return pollenPID.getError();
    }

    public double getPollenPIDAverageError() {
        return pollenPID.getAverageError();
    }

    public double getPollenStableDuration() {
        return pollenPID.getStableDuration();
    }

    public double getPollenPIDStandardDeviation() {
        return pollenPID.getStandardDeviation();
    }

    public boolean getPollenPIDErrorSpiked() {
        return pollenPID.getErrorSpike();
    }

    /* don't need now, can cause errors if called
    public double getNectarSpeed() {
        return nectarPID.getCurrentSpeed();
    }

    public double getNectarTargetSpeed() {
        return nectarPID.getTargetSpeed();
    }

    public double getNectarPower() {
        return nectarShooter.getPower();
    }

    public boolean getNectarPIDStable() {
        return nectarPID.isStable();
    }

    public double getNectarPIDError() {
        return nectarPID.getError();
    }

    public double getNectarPIDAverageError() {
        return nectarPID.getAverageError();
    }

    public double getNectarStableDuration() {
        return nectarPID.getStableDuration();
    }

    public double getNectarPIDStandardDeviation() {
        return nectarPID.getStandardDeviation();
    }

     */


    public void changePollenSpeed(int amount) {
        pollenPID.changeTargetSpeed(pollenPID.getTargetSpeed() + amount);
    }

    public void changeNectarSpeed(int amount) {
        nectarPID.changeTargetSpeed(nectarPID.getTargetSpeed() + amount);
    }

    public double getIntakePower() {
        return intakeMotor.getPower();
    }

    public float getCameraDecimation() {
        return webcam.getDecimation();
    }

    public void changeCameraDecimation(float amount) {
        webcam.changeDecimation(amount);
    }

    public void setAlliance(AllianceColor alliance) {
        this.alliance = alliance;
        webcam.changeAlliance(alliance);
    }

    public double getIMUYaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    //only used in auto
    public double getDriveDistance() {
        return getAverageDriveMotorRotations() * DRIVE_WHEEL_CIRCUMFERENCE_INCHES; //distance = rotations * circumference
    }

    //only used in auto
    public void resetDriveDistance() {
        frontLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public double[] getDriveMotorPower() {
        double[] powers = new double[4];
        powers[0] = frontLeft.getPower();
        powers[1] = frontRight.getPower();
        powers[2] = backLeft.getPower();
        powers[3] = backRight.getPower();
        return powers;
    }

    public double[] getDriveMotorRawPositions() {
        double[] positions = new double[4];
        positions[0] = frontLeft.getCurrentPosition();
        positions[1] = frontRight.getCurrentPosition();
        positions[2] = backLeft.getCurrentPosition();
        positions[3] = backRight.getCurrentPosition();
        return positions;
    }

    public double[] getDriveMotorRotations() {
        double[] positions = getDriveMotorRawPositions();
        positions[0] /= DRIVE_MOTOR_COUNTS_PER_REVOLUTION;
        positions[1] /= DRIVE_MOTOR_COUNTS_PER_REVOLUTION;
        positions[2] /= DRIVE_MOTOR_COUNTS_PER_REVOLUTION;
        positions[3] /= DRIVE_MOTOR_COUNTS_PER_REVOLUTION;
        return positions;
    }

    public double getAverageDrivePosition() {
        return getAverageOfSet(getDriveMotorRawPositions());
    }

    public double getAverageDriveMotorRotations() {
        //temp because back right wheel encoder isn't working
        //want to exclude it from average
        double[] pass = new double[3];
        double[] rots = getDriveMotorRotations();
        pass[0] = rots[0];
        pass[1] = rots[1];
        pass[2] = rots[2];
        return getAverageOfSet(pass);
    }

    private double getAverageOfSet(double[] set) {
        double total = 0;
        double denominator = set.length;

        try {
            total = set[0] + set[1] + set[2] + set[3];
        } catch (IndexOutOfBoundsException e) { //can never be too cautious...
            denominator = 0;
            for (double element : set) {
                total += element;
                denominator++;
            }
        }

        return total / denominator;
    }

}
