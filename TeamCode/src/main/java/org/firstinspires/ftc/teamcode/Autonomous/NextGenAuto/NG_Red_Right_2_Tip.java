package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.System.Launcher;
import org.firstinspires.ftc.teamcode.System.MatchSettings;

@Config
@Autonomous(group = "NextGenAuto")
public class NG_Red_Right_2_Tip extends MainAuto {

    //AUTONOMOUS SPECIFIC SETTINGS

    @Override
    protected void configureAuto() {
        alliance = MatchSettings.Alliance.RED;
        startRight();
        parkRight();

        AUTO_VELOCITY_ENABLED = true;
        CONTINUOUS_AUTO_VELOCITY = true;
    }


    @Override
    protected Action buildSequence() {
        Action opening = new SequentialAction(
                launcher.startPollenLauncherAction(),
                setLauncherVelocity(1190),
                intake.startIntakeAction(),
                driveTo(LAUNCH_A_X, LAUNCH_A_Y, LAUNCH_A_HEADING),
                adjustLauncherVelocity(),
                waitSeconds(0.1),
                autoAim.aimAction(),
                launcher.launchFourPollenAction(),
                driveTo(RED_GARDEN_END_X, RED_GARDEN_END_Y, 270),
                waitSeconds(GARDEN_WAIT_SECONDS),
                driveTo(LAUNCH_A_X, LAUNCH_A_Y, LAUNCH_A_HEADING),
                waitSeconds(1.0),
                checkAprilTag(SIDE_A_TAG_TIMEOUT_SECONDS, sideATag)
        );
        //Add Sequences here

        Action option1 = new SequentialAction(
               // adjustLauncherVelocity(),
                autoAim.aimAction(),
                launcher.launchFourPollenAction(),
                driveTo(RED_FLOWER_A_LINE_X,RED_FLOWER_A_LINE_Y,270),
                new ParallelAction(
                        intake.rampsDownAction(),
                        driveTo(RED_FLOWER_A_PICK_X, RED_FLOWER_A_PICK_Y, 270)
                ),
                intake.rampsShakeAction(),
                waitSeconds(FLOWER_A_WAIT_SECONDS),
                driveTo(RED_FLOWER_A_LINE_X, RED_FLOWER_A_LINE_Y, 270),
                intake.rampsUpAction(),
                driveTo(LAUNCH_B_X,LAUNCH_B_Y, 190),
                //adjustLauncherVelocity(),
                checkAprilTag(SIDE_A_TAG_TIMEOUT_SECONDS, sideBTag),
                autoAim.aimAction(),
                new ParallelAction(
                    launcher.launchFourPollenAction(),
                    intake.rampsDownAction()
                ),
                   //setLauncherVelocity(1180)
                driveTo(RED_FLOWER_B_PICK_X,RED_FLOWER_B_PICK_Y, 180),
                intake.rampsShakeAction(),
               driveTo(RED_FLOWER_B_LINE_X,RED_FLOWER_B_LINE_Y,190),
               //turnTo(190),
                autoAim.aimAction(),
                launcher.launchFourPollenAction(1.5)
        );

        Action tipTwoSequence = new SequentialAction(
                driveTo(B_WAYPOINT_X,B_WAYPOINT_Y,180),
                new ParallelAction(
                        intake.rampsDownAction(),
                        driveTo(LAUNCH_B_X, LAUNCH_B_Y, LAUNCH_B_HEADING)
                ),
                //setLauncherVelocity(1180),
                //adjustLauncherVelocity(),
                autoAim.aimAction(),
                checkAprilTag(0, sideBReturnTag),
                //autoAim.aimAction(),
                launcher.launchFourPollenAction(),
                driveTo(RED_FLOWER_B_PICK_X,RED_FLOWER_B_PICK_Y, 180),
                intake.rampsShakeAction(),
                driveTo(RED_FLOWER_B_LINE_X,RED_FLOWER_B_LINE_Y,190),
                autoAim.aimAction(),
                //turnTo(190),
                //driveTo(drive,LAUNCH_B_X,LAUNCH_B_Y,LAUNCH_B_HEADING),
                launcher.launchFourPollenAction(2.5),
                driveTo(B_WAYPOINT_X,B_WAYPOINT_Y,270),
                driveTo(RED_FLOWER_A_LINE_X,RED_FLOWER_A_LINE_Y,270),
                //intake.rampsDownAction(),
                driveTo(RED_FLOWER_A_PICK_X,RED_FLOWER_A_PICK_Y, 270),
                driveTo(RED_FLOWER_A_LINE_X,-44,270),
                new ParallelAction(
                        intake.rampsUpAction(),
                        checkAprilTag(SIDE_A_TAG_TIMEOUT_SECONDS,sideAReturnTag)
                ));

        Action finalOption = new SequentialAction(
                driveTo(LAUNCH_A_X,LAUNCH_A_Y,LAUNCH_A_HEADING),
                //adjustLauncherVelocity(),
                autoAim.aimAction(),
                launcher.launchFourPollenAction()
        );

        //===============================
        //AUTONOMOUS EXECUTION ORDER
        //===============================

        return new SequentialAction(
                opening,
                chooseOption(sideATag, option1,tipTwoSequence),
                ifDetected(sideAReturnTag,finalOption),
                intake.rampsUpAction(),
                driveTo(PARK_X, PARK_Y, 90),
                intake.rampsUpAction(),
                packet -> {
                    stopMechanisms();
                    return false;
                }
        );
    }
}
