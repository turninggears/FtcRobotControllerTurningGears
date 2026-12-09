
package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.System.MatchSettings;

@Config
@Autonomous(group = "NextGenAuto")
public class NG_Red_Right_Only extends MainAuto {

    // =====================================
    // AUTONOMOUS SPECIFIC SETTINGS
    // =====================================

    @Override
    protected void configureAuto() {

        alliance = MatchSettings.Alliance.RED;
        startRight();
        parkRight();
        AUTO_VELOCITY_ENABLED = true;
        CONTINUOUS_AUTO_VELOCITY = true;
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
                setLauncherVelocity(1190),
                intake.startIntakeAction(),
                driveTo(LAUNCH_A_X, LAUNCH_A_Y, LAUNCH_A_HEADING),
                waitSeconds(.25),
                aimAtTarget(),
                launcher.launchFourPollenAction()
        );

        // =====================================
        // GARDEN PICKUP AND SECOND LAUNCH
        // =====================================

        Action gardenSequence = new SequentialAction(
                driveTo(RED_GARDEN_END_X, RED_GARDEN_END_Y, 270),
                waitSeconds(GARDEN_WAIT_SECONDS),
                driveTo(LAUNCH_A_X, LAUNCH_A_Y, LAUNCH_A_HEADING),
                setLauncherVelocity(1190),
                waitSeconds(1.0),
                checkAprilTag(0.0, sideATag),
                aimAtTarget(),
                launcher.launchFourPollenAction()
        );

        // =====================================
        // FLOWER A PICKUP AND THIRD LAUNCH
        // =====================================

        Action flowerASequence = new SequentialAction(
                new ParallelAction(
                        intake.rampsDownAction(),
                        //driveTo(FLOWER_A_LINE_X, FLOWER_A_LINE_Y, 270)
                        splineTo(RED_FLOWER_A_LINE_X,RED_FLOWER_A_LINE_Y,270,180,270)//for testing
                ),
                driveTo(RED_FLOWER_A_PICK_X, RED_FLOWER_A_PICK_Y, 270),
                intake.rampsShakeAction(),
                waitSeconds(1),
                driveTo(RED_FLOWER_A_LINE_X, RED_FLOWER_A_LINE_Y, 270),
                setLauncherVelocity(1195),
                new ParallelAction(
                        driveTo(LAUNCH_A_X, LAUNCH_A_Y, 330),
                        intake.rampsUpAction()
                ),
                checkAprilTag(0.0, sideATag),
                aimAtTarget(),
                launcher.launchFourPollenAction()
        );

        // =====================================
        // AUTONOMOUS EXECUTION ORDER
        // =====================================

        return new SequentialAction(
                firstLaunch,
                gardenSequence,
                flowerASequence,
                park()
        );
    }
}
