package org.firstinspires.ftc.teamcode.System;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;

@Config
public class AutoVelocity {

    // =====================================
    // AUTOMATIC VELOCITY SETTINGS
    // =====================================

    public static boolean AUTO_VELOCITY_ENABLED = true;
    public static boolean AUTO_IDLE_ENABLED = true;

    public static double DEFAULT_VELOCITY = 1180.0;
    public static double LAUNCHER_IDLE_VELOCITY = 1150;
    public static double AUTO_IDLE_DELAY_SECONDS = .35;
    public static double VELOCITY_OFFSET_STEP = 10.0;

    // Distance calibration points in inches
    public static double DISTANCE_1 = 46.0;
    public static double DISTANCE_2 = 55.0;
    public static double DISTANCE_3 = 60.0;
    public static double DISTANCE_4 = 75.0;

    // Launcher velocity calibration points
    public static double VELOCITY_1 = 1180.0;
    public static double VELOCITY_2 = 1210.0;
    public static double VELOCITY_3 = 1240.0;
    public static double VELOCITY_4 = 1420;

    // =====================================
    // SYSTEM VARIABLES
    // =====================================

    private final Vision vision;

    private double baseTargetVelocity = DEFAULT_VELOCITY;
    private double velocityOffset = 0.0;
    private Double targetDistance = null;
    private boolean launcherIdling = false;
    private long tagLostTimeNanos = -1;

    // =====================================
    // INITIALIZATION
    // =====================================

    public AutoVelocity(Vision vision) {
        this.vision = vision;
    }

    // =====================================
    // UPDATE AUTOMATIC VELOCITY
    // =====================================
    public void update() {
        targetDistance = null;

        if (vision.isCameraStreaming() && vision.isAllianceClusterVisible()) {
            targetDistance = vision.getLauncherDistance();
        }

        boolean validTarget = targetDistance != null
                && Double.isFinite(targetDistance)
                && targetDistance > 0.0;

        if (AUTO_VELOCITY_ENABLED) {

            if (validTarget) {
                baseTargetVelocity = calculateVelocityForDistance(targetDistance);
                launcherIdling = false;
                tagLostTimeNanos = -1;

            } else if (AUTO_IDLE_ENABLED) {

                if (tagLostTimeNanos == -1) {
                    tagLostTimeNanos = System.nanoTime();
                }

                double tagLostSeconds = (System.nanoTime() - tagLostTimeNanos) / 1e9;

                launcherIdling = tagLostSeconds >= AUTO_IDLE_DELAY_SECONDS;

            } else {
                launcherIdling = false;
                tagLostTimeNanos = -1;
            }

        } else {
            launcherIdling = false;
            tagLostTimeNanos = -1;
        }

        applyVelocity();
    }
    // =====================================
    // DISTANCE-BASED VELOCITY CALCULATION
    // =====================================

    public double calculateVelocityForDistance(double distance) {

        if (distance <= DISTANCE_1) {
            return VELOCITY_1;
        }

        if (distance <= DISTANCE_2) {
            return interpolate(distance, DISTANCE_1, DISTANCE_2, VELOCITY_1, VELOCITY_2);
        }

        if (distance <= DISTANCE_3) {
            return interpolate(distance, DISTANCE_2, DISTANCE_3, VELOCITY_2, VELOCITY_3);
        }

        if (distance <= DISTANCE_4) {
            return interpolate(distance, DISTANCE_3, DISTANCE_4, VELOCITY_3, VELOCITY_4);
        }

        return VELOCITY_4;
    }

    // =====================================
    // LINEAR INTERPOLATION
    // =====================================

    private double interpolate(double distance, double startDistance, double endDistance,
                               double startVelocity, double endVelocity) {

        if (endDistance <= startDistance) {
            return startVelocity;
        }

        double fraction = (distance - startDistance) / (endDistance - startDistance);

        return startVelocity + fraction * (endVelocity - startVelocity);
    }

    // =====================================
    // APPLY LAUNCHER VELOCITY
    // =====================================

    public void applyVelocity() {
        Launcher.LAUNCHER_VELOCITY = getFinalTargetVelocity();
    }

    // =====================================
    // VELOCITY OFFSET CONTROLS
    // =====================================

    public void increaseOffset() {
        velocityOffset += VELOCITY_OFFSET_STEP;
    }

    public void decreaseOffset() {
        velocityOffset -= VELOCITY_OFFSET_STEP;
    }

    public void setVelocityOffset(double offset) {
        velocityOffset = offset;
    }

    public void resetOffset() {
        velocityOffset = 0.0;
    }

    // =====================================
    // MANUAL BASE VELOCITY
    // =====================================

    public void setBaseVelocity(double velocity) {
        baseTargetVelocity = velocity;
        launcherIdling = false;
        tagLostTimeNanos = -1;
        applyVelocity();
    }
    // =====================================
    // GET CURRENT VALUES
    // =====================================


    public boolean isLauncherIdling() {
        return launcherIdling && AUTO_VELOCITY_ENABLED && AUTO_IDLE_ENABLED;
    }

    public Double getTargetDistance() {
        return targetDistance;
    }

    public double getBaseTargetVelocity() {
        return baseTargetVelocity;
    }

    public double getVelocityOffset() {
        return velocityOffset;
    }

    public double getFinalTargetVelocity() {
        if (launcherIdling && AUTO_VELOCITY_ENABLED && AUTO_IDLE_ENABLED) {
            return Math.max(0.0, LAUNCHER_IDLE_VELOCITY);
        }

        return Math.max(0.0, baseTargetVelocity + velocityOffset);
    }
    // =====================================
    // AUTONOMOUS ACTIONS
    // =====================================

    public Action updateAction() {
        return packet -> {
            update();
            return false;
        };
    }

    public Action setBaseVelocityAction(double velocity) {
        return packet -> {
            setBaseVelocity(velocity);
            return false;
        };
    }

    public Action setVelocityOffsetAction(double offset) {
        return packet -> {
            setVelocityOffset(offset);
            applyVelocity();
            return false;
        };
    }
}