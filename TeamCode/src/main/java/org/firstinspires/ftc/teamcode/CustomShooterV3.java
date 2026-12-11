
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class CustomShooterV3 {

    private final DcMotorEx motor;

    private static final double TICKS_PER_REV = 28;

    public static double BANG_BANG_POWER = 1.0;
    public static double BANG_BANG_THRESHOLD_TPS = 40.0;

    private double kP = 0.00024;
    private double kI = 0.000001;
    private double kD = 0;
    private double kF = 0.00018;

    private double shotThreshold = 150;
    private double baselineRPM = 0;
    private double minShotRPM = 0;

    private double targetRPM = 0;
    private double currentRPM = 0;
    private double currentVelocityTPS = 0;
    private double output = 0;

    private double integral = 0;
    private double lastError = 0;
    private double filteredDerivative = 0;

    private long lastUpdate = 0;
    private long shotTime = 0;
    private long recoveryStart = 0;
    private long recoveryStableStart = 0;

    private long lastShotTime = 0;
    private long lastRecoveryMs = 0;

    private boolean shotDetected = false;
    private boolean recovering = false;
    private boolean bangBangRecovering = false;
    private boolean recoveryCompleted = false;

    public CustomShooterV3(DcMotorEx motor) {
        this.motor = motor;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setTargetRPM(double rpm) {

        if (rpm != targetRPM) {

            integral = 0;
            lastError = 0;
            filteredDerivative = 0;
        }


        targetRPM = Math.max(0, rpm);

        if (targetRPM == 0) {
            stop();
        }
    }

    public void update() {

        long now = System.nanoTime();

        if (lastUpdate == 0) {

            lastUpdate = now;

            currentVelocityTPS = motor.getVelocity();

            currentRPM = getMeasuredRPM();

            baselineRPM = currentRPM;

            return;
        }

        double dt = (now - lastUpdate) / 1e9;

        lastUpdate = now;

        dt = Math.max(0.001, Math.min(0.05, dt));

        currentVelocityTPS = motor.getVelocity();

        currentRPM = getMeasuredRPM();

        if (targetRPM <= 0) {

            motor.setPower(0);

            return;
        }

        double error = targetRPM - currentRPM;

        detectShot(now);

        boolean wasBangBang = bangBangRecovering;

        updateRecovery(now);

        if (recovering && bangBangRecovering) {

            output = Math.max(
                    0,
                    Math.min(1, BANG_BANG_POWER)
            );

            motor.setPower(output);

            integral = 0;
            lastError = error;
            filteredDerivative = 0;

            updateBaseline();

            return;
        }

        if (wasBangBang && !bangBangRecovering) {

            integral = 0;
            filteredDerivative = 0;
            lastError = error;
        }

        double derivative = (error - lastError) / dt;

        filteredDerivative =
                0.8 * filteredDerivative +
                0.2 * derivative;

        double p = kP * error;
        double d = kD * filteredDerivative;
        double f = kF * targetRPM;

        double candidateIntegral =
                integral + error * dt;

        candidateIntegral = Math.max(
                -1000,
                Math.min(1000, candidateIntegral)
        );

        double candidateOutput =
                p + kI * candidateIntegral + d + f;

        if ((candidateOutput >= 0 &&
             candidateOutput <= 1) ||
            (candidateOutput > 1 && error < 0) ||
            (candidateOutput < 0 && error > 0)) {

            integral = candidateIntegral;
        }

        output =
                p + kI * integral + d + f;

        output = Math.max(0, Math.min(1, output));

        motor.setPower(output);

        lastError = error;

        updateBaseline();
    }

    private double getMeasuredRPM() {

        return currentVelocityTPS *
                60.0 / TICKS_PER_REV;
    }

    private void detectShot(long now) {

        shotDetected = false;

        if (recovering) return;

        if (baselineRPM < targetRPM * 0.8) return;

        if (now - lastShotTime < 250_000_000L) return;

        double drop = baselineRPM - currentRPM;

        if (drop >= shotThreshold) {

            shotDetected = true;
            recovering = true;
            bangBangRecovering = true;

            shotTime = now;
            recoveryStart = now;
            lastShotTime = now;

            minShotRPM = currentRPM;

            recoveryStableStart = 0;
            recoveryCompleted = false;

            integral = 0;
            filteredDerivative = 0;
        }
    }

    private void updateRecovery(long now) {

        if (!recovering) return;

        minShotRPM = Math.min(
                minShotRPM,
                currentRPM
        );

        double targetTPS =
                targetRPM * TICKS_PER_REV / 60.0;

        double bangBangLimit =
                targetTPS - BANG_BANG_THRESHOLD_TPS;

        if (bangBangRecovering &&
                currentVelocityTPS >= bangBangLimit) {

            bangBangRecovering = false;
        }

        double recoveryTarget = targetRPM * 0.95;

        if (currentRPM >= recoveryTarget) {

            if (recoveryStableStart == 0) {
                recoveryStableStart = now;
            }

            if (now - recoveryStableStart >= 100_000_000L) {

                lastRecoveryMs =
                        (now - recoveryStart) / 1_000_000L;

                recovering = false;
                bangBangRecovering = false;
                recoveryCompleted = true;
            }

        } else {

            recoveryStableStart = 0;
        }
    }

    private void updateBaseline() {

        if (!recovering &&
                currentRPM > targetRPM * 0.8) {

            baselineRPM =
                    0.95 * baselineRPM +
                    0.05 * currentRPM;
        }
    }

    public double getRPM() {
        return currentRPM;
    }

    public double getVelocityTPS() {
        return currentVelocityTPS;
    }

    public double getOutput() {
        return output;
    }

    public double getKF() {
        return kF;
    }

    public double getMinShotRPM() {
        return minShotRPM;
    }

    public long getRecoveryMs() {
        return lastRecoveryMs;
    }

    public boolean isShotDetected() {
        return shotDetected;
    }

    public boolean isRecovering() {
        return recovering;
    }

    public boolean isBangBangRecovering() {
        return bangBangRecovering;
    }

    public boolean isRecoveryCompleted() {
        return recoveryCompleted;
    }

    public boolean isReady() {

        return targetRPM > 0 &&
                currentRPM >= targetRPM * 0.95;
    }

    public void stop() {

        targetRPM = 0;

        integral = 0;
        output = 0;

        recovering = false;
        bangBangRecovering = false;
        recoveryCompleted = false;

        motor.setPower(0);
    }

    public void setPIDF(
            double p,
            double i,
            double d,
            double f) {

        kP = p;
        kI = i;
        kD = d;
        kF = f;
    }
}
