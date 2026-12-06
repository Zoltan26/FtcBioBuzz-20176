package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class PIDController {

    private final DcMotorEx motor;
    private double targetSpeed;        //tracks target speed in ticks/second (tps), set once at the start of the loop
    private final HardwareMap hardwareMap;

    //gonna need to retune it when we have the right speed. frankly, these initial values won't really be used
    private static final double KP_DEFAULT = 0.00372; //00012
    private static final double KF_DEFAULT = 0.00054; //00056
    private static final double KS_DEFAULT = 0.102;
    private static final double KV_DEFAULT = 0.008;

    private double Kp = KP_DEFAULT;  //how fast/slow the system moves towards 0 error
    private double Kf = KF_DEFAULT;  //estimates based on speed, predicts (more or less accurately) power requirement
    private double Ks = KS_DEFAULT;  //power needed to overcome static friction
    private double Kv = KV_DEFAULT;
    //target = 1350
    //6 volleys, raise by 60

    private double error;
    private double averageError = 0;
    private double standardDeviation = 0;
    private double totalDeviation = 0;
    private double averageDenominator = 0;
    private double totalError = 0;
    private boolean calculatingAverage = false;

    private int stableFails = 0;
    private double stableDuration = 0;
    private boolean wasSpike = false;

    public PIDController(DcMotor motor, HardwareMap hardwareMap, double targetSpeed) {
        this((DcMotorEx) motor, hardwareMap, targetSpeed);
    }

    public PIDController(DcMotorEx motor, HardwareMap hardwareMap, double targetSpeed) {
        this.motor = motor;
        this.targetSpeed = clamp(targetSpeed, 0, 2000);
        this.hardwareMap = hardwareMap;
    }

    public void resetAverageCalculation() {
        averageError = 0;
        averageDenominator = 0;
        standardDeviation = 0;
        totalError = 0;
    }

    public void startAverageCalculation() {
        resetAverageCalculation();
        calculatingAverage = true;
    }

    public void stopAverageCalculation() {
        resetAverageCalculation();
        calculatingAverage = false;
    }

    public boolean isCalculatingAverage() {
        return calculatingAverage;
    }

    public void loop() {

        //the actual PID control
        error = targetSpeed - motor.getVelocity();
        double voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
        double voltageAdd = clamp((12 - voltage) * Kv, 0, 0.15);
        //when voltage is above 12, does nothing, when at 10, hits max at +15% power

        double output = (error * Kp) + (targetSpeed * Kf) + Ks + voltageAdd;
        motor.setPower(clamp(output, 0.55, 1));

        //statistics calculation
        if (calculatingAverage) {
            totalError += error;
            averageDenominator++;
            averageError = totalError / averageDenominator;
            totalDeviation += error - averageError;
            standardDeviation = totalDeviation / averageDenominator;
        }

        if (isStable()) {
            stableDuration++;
        } else {
            stableDuration = 0;
        }
    }

    public double getError() {
        return error;
    }

    public double getCurrentSpeed() {
        return motor.getVelocity();
    }

    public double getTargetSpeed() {
        return this.targetSpeed;
    }

    public double getAverageError() {
        return this.averageError;
    }

    public double getStandardDeviation() {
        return this.standardDeviation;
    }

    public double getStableDuration() {
        //times 30ms per loop, divided by 1000 ms/s. returns approx. value in seconds

        if (isStable()) {
            return (this.stableDuration * 30) / 1000;
        } else {
            return stableDuration = 0;
        }
    }

    public void tune(double Kp, double Kf, double Ks, double speed) {
        this.Kp = Kp;
        this.Kf = Kf;
        this.Ks = Ks;
        this.targetSpeed = speed;
    }

    public void resetDefaults() {
        this.Kp = KP_DEFAULT;
        this.Ks = KS_DEFAULT;
        this.Kf = KF_DEFAULT;
        this.Kv = KV_DEFAULT;
    }

    public void maxPowerMode() {
        this.Kp = 0;
        this.Ks = 0;
        this.Kf = 1;
        this.Kv = 0;
    }

    public void changeTargetSpeed(double targetSpeed) {
        this.targetSpeed = clamp(targetSpeed, 0, 2000);
    }

    public static double clamp(double value, double lowBound, double highBound) {
        return value <= lowBound ? lowBound : Math.min(highBound, value);
    }

    public boolean isStable() {
        //if within small error: stable
        //if one small miss: stable
        //if many misses: fail
        //also has tolerance for calling several times per loop

        error = targetSpeed - getCurrentSpeed();

        if (Math.abs(error) <= 75) {
            stableFails = 0;
            return true;
        } else {
            stableFails++;
            return stableFails <= 10;
        }
    }

    public boolean errorSpike() {
        //if error is significantly larger than standard deviation, that's a spike
        boolean isSpiking;

        if (isStable()) {
            isSpiking = Math.abs(error) >= 150;
        } else {
            isSpiking = false; //not a spike if not stable
        }

        if (isSpiking && !wasSpike) {
            //only return true if not previously returning spike
            wasSpike = true;
            return true;
        } else if (!isSpiking) {
            //reset if not spiking
            wasSpike = false;
            return false;
        } else {
            //isSpiking but wasSpiking, so don't return true again for the same spike
            return false;
        }
    }

}
