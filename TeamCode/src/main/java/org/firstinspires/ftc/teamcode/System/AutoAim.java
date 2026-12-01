package org.firstinspires.ftc.teamcode.System;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDriveBiobuzz;

@Config
public class AutoAim {

    // ========================================
    // AUTO AIM SETTINGS
    // ========================================

    public static double AUTO_AIM_KP = 0.025;
    public static double AUTO_AIM_MAX_TURN = 0.35;
    public static double AUTO_AIM_MIN_TURN = 0.1;

    public static double AUTO_AIM_OFFSET_DEGREES = 0.75;
    public static double AUTO_AIM_DIRECTION = 1.0;

    public static boolean AUTO_AIM_ENABLED = true;

    // ========================================
    // AUTONOMOUS SETTINGS
    // ========================================

    public static double AIM_TIMEOUT = 1.5;
    public static double AIM_SETTLE_TIME = 0.15;

    // ========================================
    // ROBOT SYSTEMS
    // ========================================

    private final MecanumDriveBiobuzz drive;
    private final Vision vision;

    public AutoAim(MecanumDriveBiobuzz drive, Vision vision) {
        this.drive = drive;
        this.vision = vision;
    }

    // ========================================
    // GET ADJUSTED AIM CORRECTION
    // ========================================

    public static Double getAdjustedAimCorrection(Vision vision) {

        if (!vision.isCameraStreaming()) {
            return null;
        }

        Double correction = vision.getAllianceAimCorrection();

        if (correction == null || !Double.isFinite(correction)) {
            return null;
        }

        return correction + AUTO_AIM_OFFSET_DEGREES;
    }

    // ========================================
    // CHECK ALIGNMENT
    // ========================================

    public static boolean isAligned(double correctionDegrees) {

        return Math.abs(correctionDegrees)
                <= Vision.AIM_TOLERANCE_DEGREES;
    }

    // ========================================
    // CALCULATE AUTOMATIC TURN
    // ========================================

    public static double calculateAutoAimTurn(
            double correctionDegrees) {

        if (isAligned(correctionDegrees)) {
            return 0.0;
        }

        double turnPower =
                correctionDegrees * AUTO_AIM_KP;

        turnPower = Math.max(
                -Math.abs(AUTO_AIM_MAX_TURN),
                Math.min(
                        Math.abs(AUTO_AIM_MAX_TURN),
                        turnPower
                )
        );

        if (AUTO_AIM_MIN_TURN > 0.0
                && Math.abs(turnPower) < AUTO_AIM_MIN_TURN) {

            turnPower = Math.copySign(
                    AUTO_AIM_MIN_TURN,
                    turnPower
            );
        }

        return turnPower * AUTO_AIM_DIRECTION;
    }

    // ========================================
    // AUTONOMOUS AIM ACTION
    // ========================================

    public Action aimAction() {

        return new Action() {

            private long startNanos = -1;
            private long alignedNanos = -1;

            @Override
            public boolean run(TelemetryPacket packet) {

                long now = System.nanoTime();

                if (startNanos < 0) {
                    startNanos = now;
                }

                drive.updatePoseEstimate();

                // Auto aim disabled
                if (!AUTO_AIM_ENABLED) {
                    stopDrive();
                    return false;
                }

                // Aiming timeout
                if ((now - startNanos) / 1e9 >= AIM_TIMEOUT) {
                    stopDrive();
                    return false;
                }

                Double correction =
                        getAdjustedAimCorrection(vision);

                // No valid alliance AprilTag
                if (correction == null) {

                    alignedNanos = -1;
                    stopDrive();
                    return true;
                }

                // Robot correctly aligned
                if (isAligned(correction)) {

                    stopDrive();

                    if (alignedNanos < 0) {
                        alignedNanos = now;
                    }

                    return (now - alignedNanos) / 1e9
                            < AIM_SETTLE_TIME;
                }

                alignedNanos = -1;

                // Calculate turning power
                double turnPower =
                        calculateAutoAimTurn(correction);

                // Rotate robot without translation
                drive.setDrivePowers(
                        new PoseVelocity2d(
                                new Vector2d(0, 0),
                                turnPower
                        )
                );

                return true;
            }
        };
    }

    // ========================================
    // STOP DRIVE MOTORS
    // ========================================

    private void stopDrive() {

        drive.setDrivePowers(
                new PoseVelocity2d(
                        new Vector2d(0, 0),
                        0
                )
        );
    }
}