package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.System.MatchSettings;

@Config
@Autonomous(group = "NextGenAuto")
public class NG_Red_Left_Only extends MainAuto {

    // =====================================
    // AUTONOMOUS SPECIFIC SETTINGS
    // =====================================

    @Override
    protected void configureAuto() {

        alliance = MatchSettings.Alliance.RED;
        startLeft();
        parkLeft();
        AUTO_VELOCITY_ENABLED = true;
        CONTINUOUS_AUTO_VELOCITY = true;
        USE_PARK_WAYPOINT = true;
    }

    // =====================================
    // AUTONOMOUS ACTION SEQUENCE
    // =====================================

    @Override
    protected Action buildSequence() {

        // =====================================
        // FIRST LAUNCH
        // =====================================

        Action firstLaunch = new SequentialAction(
                launcher.startPollenLauncherAction(),
                //setLauncherVelocity(1185),
                intake.startIntakeAction(),
                checkAprilTag(0.0, sideBTag),
                waitSeconds(1),
                launcher.launchFourPollenAction(),
                driveTo(LAUNCH_C_X,LAUNCH_C_Y,LAUNCH_C_HEADING),
                new ParallelAction(
                        driveTo(RED_FLOWER_B_LINE_X, RED_FLOWER_B_LINE_Y, 180),
                        intake.rampsDownAction())

        );

        // =====================================
        // FLOWER B PICKUP AND SECOND LAUNCH
        // =====================================

        Action flowerBSequence = new SequentialAction(
               // setLauncherVelocity(1175),
                driveTo(RED_FLOWER_B_PICK_X, RED_FLOWER_B_PICK_Y, 180),
                intake.rampsShakeAction(),
                driveTo(RED_FLOWER_B_LINE_X,RED_FLOWER_B_LINE_Y,180),
                turnTo(190),
                autoAim.aimAction(),
                //waitSeconds(FLOWER_B_WAIT_SECONDS),
                launcher.launchFourPollenAction(3.0),
                //driveTo(RED_FLOWER_B_LINE_X, RED_FLOWER_B_LINE_Y, 180),
                intake.rampsUpAction()
        );

        // =====================================
        // AUTONOMOUS EXECUTION ORDER
        // =====================================

        return new SequentialAction(
                firstLaunch,
                flowerBSequence,
                park()
        );
    }
}