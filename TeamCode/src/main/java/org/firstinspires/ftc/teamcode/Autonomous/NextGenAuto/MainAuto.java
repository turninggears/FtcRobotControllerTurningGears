
package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDriveBiobuzz;
import org.firstinspires.ftc.teamcode.System.Intake;
import org.firstinspires.ftc.teamcode.System.Launcher;
import org.firstinspires.ftc.teamcode.System.MatchSettings;
import org.firstinspires.ftc.teamcode.System.Vision;
import org.firstinspires.ftc.teamcode.System.Lights;
import org.firstinspires.ftc.teamcode.System.AutoAim;
import org.firstinspires.ftc.teamcode.System.AutoVelocity;

@Config
public abstract class MainAuto extends LinearOpMode {

    // =====================================
    // SHARED ROBOT SYSTEMS
    // =====================================

    protected MecanumDriveBiobuzz drive;
    protected Launcher launcher;
    protected Intake intake;
    protected Vision vision;
    protected Lights lights;
    protected AutoAim autoAim;
    protected MatchSettings.Alliance alliance;
    protected AutoVelocity autoVelocity;

    // =====================================
    // SHARED TIMING SETTINGS
    // =====================================

    public static double AUTO_PARK_TRIGGER_SECONDS = 27.0;

    public static double SIDE_A_TAG_TIMEOUT_SECONDS = 0.01;

    public static int REQUIRED_TAG_DETECTIONS = 3;

    public static double GARDEN_WAIT_SECONDS = 0.01;

    public static double FLOWER_A_WAIT_SECONDS = 0.5;

    public static double FLOWER_B_WAIT_SECONDS = 0.75;

    // =====================================
    // SYSTEM ENABLE / DISABLE SETTINGS
    // =====================================

    public static boolean LIGHTS_ENABLED = true;

    public static boolean EMERGENCY_PARK_ENABLED = true;
    public static boolean POSITION_TELEMETRY_ENABLED = true;

    protected boolean AUTO_VELOCITY_ENABLED = false;
    protected boolean CONTINUOUS_AUTO_VELOCITY = false;

    // =====================================
    // DEFAULT STARTING POSITION
    // =====================================

    protected double RIGHT_START_X = 63.5;
    protected double RIGHT_START_Y = -10.5;
    protected double RIGHT_START_HEADING = 0;

    protected double LEFT_START_X = -63.5;
    protected double LEFT_START_Y = -10.5;
    protected double LEFT_START_HEADING = 180;

    protected double PARK_ONLY_START_X = -63.5;
    protected double PARK_ONLY_START_Y = -53;

    protected double PARK_ONLY_START_HEADING = 180;


    //selected starting position
    protected double START_X = Double.NaN;
    protected double START_Y = Double.NaN;
    protected double START_HEADING = Double.NaN;


    // ====================================
    // LAUNCH POSITION A
    // =====================================

    protected double LAUNCH_A_X = 54;
    protected double LAUNCH_A_Y = -35;
    protected double LAUNCH_A_HEADING = 325;

    protected double LAUNCH_A_TAG_READ_X = 60;
    protected double LAUNCH_A_TAG_READ_Y = -35;

    // =====================================
    // GARDEN POSITIONS
    // =====================================



    protected double RED_GARDEN_END_X = 61.5;
    protected double RED_GARDEN_END_Y = -66.0;

    protected double BLUE_GARDEN_END_X = 62;
    protected double BLUE_GARDEN_END_Y = -66;

    // =====================================
    // FLOWER A POSITIONS
    // =====================================

    protected double RED_FLOWER_A_LINE_X = 16;
    protected double RED_FLOWER_A_LINE_Y = -48;

    protected double RED_FLOWER_A_PICK_X = 20;//24
    protected double RED_FLOWER_A_PICK_Y = -56;//-53

    protected double BLUE_FLOWER_A_LINE_X = 16;
    protected double BLUE_FLOWER_A_LINE_Y = -48;

    protected double BLUE_FLOWER_A_PICK_X = 20;//24
    protected double BLUE_FLOWER_A_PICK_Y = -56;//-53

    // =====================================
    // SIDE B WAYPOINT
    // =====================================

    protected double B_WAYPOINT_X = -15;
    protected double B_WAYPOINT_Y = -35;

    // =====================================
    // LAUNCH POSITION B
    // =====================================

    protected double LAUNCH_B_X = -54;
    protected double LAUNCH_B_Y = -8;
    protected double LAUNCH_B_HEADING = 185;

    // =====================================
    // LAUNCH POSITION C
    // =====================================

    protected double LAUNCH_C_X = -54;
    protected double LAUNCH_C_Y = -6;
    protected double LAUNCH_C_HEADING = 180;

    // =====================================
    // FLOWER B POSITIONS
    // =====================================

    protected double RED_FLOWER_B_LINE_X = -52;//-50
    protected double RED_FLOWER_B_LINE_Y = -26.00;

    protected double RED_FLOWER_B_PICK_X = -64;//-58
    protected double RED_FLOWER_B_PICK_Y = -26.00;//-20.07

    protected double BLUE_FLOWER_B_LINE_X = -50;
    protected double BLUE_FLOWER_B_LINE_Y = -20;

    protected double BLUE_FLOWER_B_PICK_X = -63;
    protected double BLUE_FLOWER_B_PICK_Y = -20;

    // =====================================
    // PARKING POSITION
    // =====================================

    protected double RIGHT_PARK_X = -24.5;//-22
    protected double RIGHT_PARK_Y = -54;//-49
    protected double RIGHT_PARK_HEADING = 90;

    protected double LEFT_PARK_X = -53;
    protected double LEFT_PARK_Y = -54;
    protected double LEFT_PARK_HEADING = 90;

    //selected parking position
    protected double PARK_X = Double.NaN;
    protected double PARK_Y = Double.NaN;
    protected double PARK_HEADING = Double.NaN;

    // =====================================
    // EMERGENCY PARKING WAYPOINT
    // =====================================

    protected boolean USE_PARK_WAYPOINT = false;

    protected double PARK_WAYPOINT_X = -48;
    protected double PARK_WAYPOINT_Y = -36;
    protected double PARK_WAYPOINT_HEADING = 90;

    // =====================================
    // APRILTAG DETECTION VARIABLES
    // =====================================

    protected boolean[] sideATag = {false};
    protected boolean[] sideBTag = {false};
    protected boolean[] sideBReturnTag = {false};
    protected boolean[] sideAReturnTag = {false};

    // =====================================
    // INDIVIDUAL AUTONOMOUS REQUIREMENTS
    // =====================================

    protected abstract void configureAuto();

    protected abstract Action buildSequence();

    protected  void startRight() {
        START_X = RIGHT_START_X;
        START_Y = RIGHT_START_Y;
        START_HEADING = RIGHT_START_HEADING;
    }

    protected void startLeft() {
        START_X = LEFT_START_X;
        START_Y = LEFT_START_Y;
        START_HEADING = LEFT_START_HEADING;
    }

    protected void startParkOnly() {
        START_X = PARK_ONLY_START_X;
        START_Y = PARK_ONLY_START_Y;
        START_HEADING = PARK_ONLY_START_HEADING;
    }

    // =====================================
// PARKING POSITION SELECTION
// =====================================

    protected void parkRight() {
        PARK_X = RIGHT_PARK_X;
        PARK_Y = RIGHT_PARK_Y;
        PARK_HEADING = RIGHT_PARK_HEADING;
    }

    protected void parkLeft() {
        PARK_X = LEFT_PARK_X;
        PARK_Y = LEFT_PARK_Y;
        PARK_HEADING = LEFT_PARK_HEADING;
    }

    // =====================================
    // INITIALIZE ROBOT HARDWARE
    // =====================================

    private void initializeHardware() {
        MatchSettings.setAlliance(alliance);

        if (!Double.isFinite(START_X) || !Double.isFinite(START_Y)
                || !Double.isFinite(START_HEADING)) {
            throw new IllegalStateException("Starting position not selected.");
        }

        if (!Double.isFinite(PARK_X) || !Double.isFinite(PARK_Y)
                || !Double.isFinite(PARK_HEADING)) {
            throw new IllegalStateException("Parking position not selected.");
        }

        Pose2d startPose = new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING));
        drive = new MecanumDriveBiobuzz(hardwareMap, startPose);

        launcher = new Launcher(
                hardwareMap,
                telemetry
        );

        intake = new Intake(
                hardwareMap,
                telemetry
        );

        vision = new Vision(hardwareMap);

        autoAim = new AutoAim(drive, vision);
        autoVelocity = new AutoVelocity(vision);
        autoVelocity.setBaseVelocity(AutoVelocity.DEFAULT_VELOCITY);

        if (LIGHTS_ENABLED) {

            lights = new Lights(hardwareMap);

            lights.setAllianceLights();

        }
    }

    // =====================================
// CONTINUOUS SYSTEM UPDATES
// =====================================

    private void updateSystems() {
        if (AUTO_VELOCITY_ENABLED && CONTINUOUS_AUTO_VELOCITY) {
            autoVelocity.update();
        }

        launcher.updatePollenLauncher();

        if (LIGHTS_ENABLED && lights != null) {
            lights.updateAimLight(vision);
        }

        updatePositionTelemetry();
    }
    // =====================================
// ROBOT POSITION TELEMETRY
// =====================================

    private void updatePositionTelemetry() {
        if (!POSITION_TELEMETRY_ENABLED) return;

        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        double heading = (Math.toDegrees(pose.heading.toDouble()) + 360) % 360;

        telemetry.addData("Actual X", "%.2f in", pose.position.x);
        telemetry.addData("Actual Y", "%.2f in", pose.position.y);
        telemetry.addData("Actual Heading", "%.2f deg", heading);
        telemetry.update();
    }
    // =====================================
    // STRAIGHT LINE MOVEMENT
    // =====================================

    protected Action driveTo(
            double x,
            double y,
            double headingDegrees) {

        return new Action() {

            private Action trajectory;

            @Override
            public boolean run(TelemetryPacket packet) {

                if (trajectory == null) {

                    drive.updatePoseEstimate();

                    Pose2d currentPose =
                            drive.localizer.getPose();

                    trajectory = drive.actionBuilder(currentPose)
                            .strafeToLinearHeading(
                                    new Vector2d(x, y),
                                    Math.toRadians(headingDegrees)
                            )
                            .build();
                }

                return trajectory.run(packet);
            }
        };
    }

    // =====================================
    // SPLINE MOVEMENT
    // =====================================

    protected Action splineTo(
            double x,
            double y,
            double headingDegrees,
            double startTangentDegrees,
            double endTangentDegrees) {

        return new Action() {

            private Action trajectory;

            @Override
            public boolean run(TelemetryPacket packet) {

                if (trajectory == null) {

                    drive.updatePoseEstimate();

                    Pose2d currentPose =
                            drive.localizer.getPose();

                    trajectory = drive.actionBuilder(currentPose)
                            .setTangent(
                                    Math.toRadians(startTangentDegrees)
                            )
                            .splineToLinearHeading(
                                    new Pose2d(
                                            x,
                                            y,
                                            Math.toRadians(headingDegrees)
                                    ),
                                    Math.toRadians(endTangentDegrees)
                            )
                            .build();
                }

                return trajectory.run(packet);
            }
        };
    }

    // =====================================
    // TURN TO HEADING
    // =====================================

    protected Action turnTo(double headingDegrees) {

        return new Action() {

            private Action turnAction;

            @Override
            public boolean run(TelemetryPacket packet) {

                if (turnAction == null) {

                    drive.updatePoseEstimate();

                    Pose2d currentPose =
                            drive.localizer.getPose();

                    turnAction = drive.actionBuilder(currentPose)
                            .turnTo(
                                    Math.toRadians(headingDegrees)
                            )
                            .build();
                }

                return turnAction.run(packet);
            }
        };
    }

    // =====================================
    // WAIT ACTION
    // =====================================

    protected Action waitSeconds(double seconds) {

        return new Action() {

            private long startNanos = -1;

            @Override
            public boolean run(TelemetryPacket packet) {

                if (startNanos < 0) {

                    startNanos = System.nanoTime();

                }

                double elapsed =
                        (System.nanoTime() - startNanos) / 1e9;

                return elapsed < seconds;
            }
        };
    }

    // =====================================
    // APRILTAG DETECTION
    // =====================================

    protected Action checkAprilTag(
            double timeoutSeconds,
            boolean[] detected) {

        return new Action() {

            private long startNanos = -1;

            private int consecutive = 0;

            @Override
            public boolean run(TelemetryPacket packet) {

                if (startNanos < 0) {

                    startNanos = System.nanoTime();

                    detected[0] = false;
                }

                boolean visible =
                        vision.isAllianceClusterVisible();

                consecutive = visible
                        ? consecutive + 1
                        : 0;

                double elapsed =
                        (System.nanoTime() - startNanos) / 1e9;

                if (consecutive >=
                        Math.max(1, REQUIRED_TAG_DETECTIONS)) {

                    detected[0] = true;

                    return false;
                }

                if (timeoutSeconds > 0 &&
                        elapsed >= timeoutSeconds) {

                    return false;
                }

                return true;
            }
        };
    }

    // =====================================
    // CONDITIONAL ACTION
    // =====================================

    protected Action ifDetected(
            boolean[] detected,
            Action yesAction) {

        return packet -> {

            if (!detected[0]) {

                return false;

            }

            return yesAction.run(packet);
        };
    }

    // =====================================
    // SELECT BETWEEN TWO OPTIONS
    // =====================================

    protected Action chooseOption(
            boolean[] detected,
            Action option1,
            Action option2) {

        return new Action() {

            private Action selectedAction;

            @Override
            public boolean run(TelemetryPacket packet) {

                if (selectedAction == null) {

                    selectedAction = detected[0]
                            ? option1
                            : option2;
                }

                return selectedAction.run(packet);
            }
        };
    }

    // =====================================
    // EMPTY ACTION
    // =====================================

    protected Action noAction = packet -> false;

// =====================================
// SET LAUNCHER VELOCITY
// =====================================

    protected Action setLauncherVelocity(double velocity) {
        return autoVelocity.setBaseVelocityAction(velocity);
    }

// =====================================
// AUTOMATIC LAUNCHER VELOCITY
// =====================================

    protected Action adjustLauncherVelocity() {
        return packet -> {
            if (AUTO_VELOCITY_ENABLED) {
                autoVelocity.update();
            }
            return false;
        };
    }

// =====================================
// AUTO AIM
// =====================================

    protected Action aimAtTarget() {
        return autoAim.aimAction();
    }

    // =====================================
    // STOP DRIVETRAIN
    // =====================================

    protected void stopDrive() {

        if (drive != null) {

            drive.setDrivePowers(
                    new PoseVelocity2d(
                            new Vector2d(0, 0),
                            0
                    )
            );
        }
    }

    // =====================================
    // STOP MECHANISMS
    // =====================================

    protected void stopMechanisms() {
        try {
            if (launcher != null) {
                launcher.stopPollenLauncher();
            }
        } finally {
            if (intake != null) {
                intake.stop();
                intake.stopDeflector();
            }
        }
    }

    // =====================================
    // STOP MECHANISMS ACTION
    // =====================================

    protected Action stopMechanismsAction() {

        return packet -> {

            stopMechanisms();

            return false;
        };
    }

    // =====================================
    // NORMAL PARKING ACTION
    // =====================================

    protected Action park() {

        return new SequentialAction(
                driveTo(PARK_X, PARK_Y, PARK_HEADING),
                intake.rampsUpAction(),
                stopMechanismsAction()
        );
    }

    // =====================================
    // BUILD EMERGENCY PARKING ROUTE
    // =====================================

    private Action buildEmergencyPark() {

        if (USE_PARK_WAYPOINT) {

            return new SequentialAction(

                    driveTo(
                            PARK_WAYPOINT_X,
                            PARK_WAYPOINT_Y,
                            PARK_WAYPOINT_HEADING
                    ),

                    park()
            );
        }

        return park();
    }

    // =====================================
    // AUTOMATIC EMERGENCY PARK MONITOR
    // =====================================

    private Action parkAtTimeout(Action normalSequence) {

        return new Action() {

            private Action emergencyPark;

            private boolean parkingStarted = false;

            @Override
            public boolean run(TelemetryPacket packet) {

                if (isStopRequested()) {

                    stopDrive();

                    return false;
                }

                updateSystems();

                double elapsed = getRuntime();

                if (EMERGENCY_PARK_ENABLED &&
                        !parkingStarted &&
                        elapsed >= AUTO_PARK_TRIGGER_SECONDS) {

                    parkingStarted = true;

                    stopDrive();
                    intake.stopDeflector();

                    emergencyPark = buildEmergencyPark();
                }
                if (parkingStarted) {return emergencyPark.run(packet);
                }

                boolean running =
                        normalSequence.run(packet);

                if (!running) {
                    stopDrive();
                }
                return running;
            }
        };
    }

    // =====================================
    // HARDWARE SHUTDOWN
    // =====================================

    private void cleanup() {

        try {

            stopDrive();

        } finally {

            try {

                stopMechanisms();

            } finally {

                try {

                    if (lights != null) {

                        lights.lightOff(0);
                        lights.lightOff(1);
                        lights.lightOff(2);

                    }

                } finally {

                    if (vision != null) {

                        vision.close();

                    }
                }
            }
        }
    }

    // =====================================
    // MAIN AUTONOMOUS EXECUTION
    // =====================================

    @Override
    public final void runOpMode() {

        try {

            configureAuto();

            if (alliance == null) {

                throw new IllegalStateException(
                        "Autonomous alliance has not been configured."
                );
            }

            initializeHardware();

            telemetry = new MultipleTelemetry(
                    telemetry,
                    FtcDashboard.getInstance().getTelemetry()
            );

            telemetry.addData(
                    "Autonomous",
                    getClass().getSimpleName()
            );

            telemetry.addData(
                    "Alliance",
                    MatchSettings.getAlliance()
            );

            telemetry.addLine("Waiting for START");

            telemetry.update();

            while (opModeInInit() && !isStopRequested()) {
                telemetry.addData("Autonomous", getClass().getSimpleName());
                telemetry.addData("Alliance", MatchSettings.getAlliance());
                telemetry.addLine("Waiting for START");
                updatePositionTelemetry();
                telemetry.update();
                sleep(50);
            }

            waitForStart();

            if (isStopRequested()) {

                return;

            }

            resetRuntime();

            Action normalSequence = buildSequence();

            Actions.runBlocking(
                    parkAtTimeout(normalSequence)
            );

        } finally {

            cleanup();

        }
    }
}
