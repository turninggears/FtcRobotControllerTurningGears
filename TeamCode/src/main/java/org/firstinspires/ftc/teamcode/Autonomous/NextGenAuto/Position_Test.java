package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDriveBiobuzz;

@Disabled
@Config
@Autonomous(group = "NextGenAuto")
public class Position_Test extends OpMode {

    // =====================================
    // STARTING POSITION
    // =====================================

    public static double START_X = 63.5;
    public static double START_Y = -10.5;
    public static double START_HEADING = 0;

    private MecanumDriveBiobuzz drive;

    // =====================================
    // INITIALIZATION
    // =====================================

    @Override
    public void init() {
        Pose2d startPose = new Pose2d(
                START_X, START_Y, Math.toRadians(START_HEADING));

        drive = new MecanumDriveBiobuzz(hardwareMap, startPose);

        updatePosition();
    }

    // =====================================
    // UPDATE POSITION DURING INIT
    // =====================================

    @Override
    public void init_loop() {
        updatePosition();
    }

    // =====================================
    // UPDATE POSITION AFTER START
    // =====================================

    @Override
    public void loop() {
        updatePosition();
    }

    // =====================================
    // POSITION TELEMETRY
    // =====================================

    private void updatePosition() {
        drive.updatePoseEstimate();

        Pose2d pose = drive.localizer.getPose();

        double heading = Math.toDegrees(pose.heading.toDouble());
        heading = (heading + 360) % 360;

        telemetry.addData("X Position", "%.2f", pose.position.x);
        telemetry.addData("Y Position", "%.2f", pose.position.y);
        telemetry.addData("Heading", "%.2f degrees", heading);

        telemetry.update();
    }
}