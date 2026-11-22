package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class PIDController {

    private final DcMotorEx motor;
    private double targetSpeed;        //tracks target speed in ticks/second (tps), set once at the start of the loop

    //gonna need to retune it when we have the right speed. frankly, these initial values won't really be used
    private static final double KP_DEFAULT = 0.00012;
    private static final double KF_DEFAULT = 0.00056;
    private static final double KS_DEFAULT = 0.103;

    private double Kp = KP_DEFAULT;  //how fast/slow the system moves towards 0 error
    private double Kf = KF_DEFAULT;  //estimates based on speed, predicts (more or less accurately) power requirement
    private double Ks = KS_DEFAULT;  //power needed to overcome static friction
    //target = 1330
    //6 volleys, raise by 60

    private double error;
    private double averageError = 0;
    private double standardDeviation = 0;
    private double averageDenominator = 0;
    private double totalError = 0;
    private boolean calculatingAverage = false;
    private final double spikeFactor = 5;

    protected final double STABILIZATION_TOLERANCE = 50;

    public PIDController(DcMotor motor, double targetSpeed) {
        this((DcMotorEx) motor, targetSpeed);
    }

    public PIDController(DcMotorEx motor, double targetSpeed) {
        this.motor = motor;
        this.targetSpeed = clamp(targetSpeed, 0, 2000);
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
        error = targetSpeed - motor.getVelocity();

        double output = (error * Kp) + (targetSpeed * Kf) + Ks;
        motor.setPower(clamp(output, 0, 1));

        if (calculatingAverage) {
            totalError += error;
            averageDenominator++;
            averageError = totalError / averageDenominator;
            standardDeviation += (error - averageError) / averageDenominator;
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
    }

    public void maxPowerMode() {
        this.Kp = 0;
        this.Ks = 0;
        this.Kf = 1;
    }

    public void changeTargetSpeed(double targetSpeed) {
        this.targetSpeed = clamp(targetSpeed, 0, 2000);
    }

    public static double clamp(double value, double lowBound, double highBound) {
        return value <= lowBound ? lowBound : Math.min(highBound, value);
    }

    public boolean isStable() {
        //just needs to know when the PID has gotten close to target
        //use to start average error tracking while ignoring the big error spike at the start

        return Math.abs(error) <= STABILIZATION_TOLERANCE;
    }

}
