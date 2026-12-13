package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.System.MatchSettings;

@Disabled
@Config
@Autonomous(group = "NextGenAuto")
public class NG_Blue_Right_2_Tip extends MainAuto {

    //AUTONOMOUS SPECIFIC SETTINGS

    @Override
    protected void configureAuto() {
        alliance = MatchSettings.Alliance.BLUE;
        startRight();
        parkRight();

        AUTO_VELOCITY_ENABLED = true;
        CONTINUOUS_AUTO_VELOCITY = false;
    }


    @Override
    protected Action buildSequence() {
        Action opening = new SequentialAction(
                launcher.startPollenLauncherAction(),
                setLauncherVelocity(1190),
                intake.startIntakeAction(),
                driveTo(LAUNCH_A_X, LAUNCH_A_Y, LAUNCH_A_HEADING),
                adjustLauncherVelocity(),
                waitSeconds(0.5),
                autoAim.aimAction(),
                launcher.launchFourPollenAction(),
                driveTo(BLUE_GARDEN_END_X, BLUE_GARDEN_END_Y, 270),
                waitSeconds(GARDEN_WAIT_SECONDS),
                driveTo(LAUNCH_A_TAG_READ_X, LAUNCH_A_TAG_READ_Y, LAUNCH_A_HEADING),
                checkAprilTag(SIDE_A_TAG_TIMEOUT_SECONDS, sideATag)
        );
        //Add Sequences here

        Action option1 = new SequentialAction(
                adjustLauncherVelocity(),
                autoAim.aimAction(),
                launcher.launchFourPollenAction(),
                new ParallelAction(
                        intake.rampsDownAction(),
                        //driveTo(BLUE_FLOWER_A_LINE_X, BLUE_FLOWER_A_LINE_Y, 270)),
                        splineTo(BLUE_FLOWER_A_LINE_X,BLUE_FLOWER_A_LINE_Y,270,195,250),
                driveTo(BLUE_FLOWER_A_PICK_X, BLUE_FLOWER_A_PICK_Y, 270),
                intake.rampsShakeAction(),
                waitSeconds(FLOWER_A_WAIT_SECONDS),
                driveTo(BLUE_FLOWER_A_LINE_X, BLUE_FLOWER_A_LINE_Y, 270),
                waitSeconds(.5),
                intake.rampsUpAction(),
                new ParallelAction(
                        splineTo(LAUNCH_B_X, LAUNCH_B_Y,
                                LAUNCH_B_HEADING, 175, 135),
                        intake.rampsDownAction()//,
                   //setLauncherVelocity(1180)
                ),
                checkAprilTag(0, sideBReturnTag),
                autoAim.aimAction(),
                launcher.launchFourPollenAction(),
                driveTo(BLUE_FLOWER_B_PICK_X,BLUE_FLOWER_B_PICK_Y, 180),
                intake.rampsShakeAction(),
               //turnTo(190),
                autoAim.aimAction(),
                launcher.launchFourPollenAction(2.5)
        ));

        Action tipTwoSequence = new SequentialAction(
                new ParallelAction(
                        splineTo(LAUNCH_B_X, LAUNCH_B_Y,
                                LAUNCH_B_HEADING, 180, 135),
                        intake.rampsDownAction(),
                       setLauncherVelocity(1180)
                ),
                adjustLauncherVelocity(),
                checkAprilTag(0, sideBReturnTag),
                autoAim.aimAction(),
                launcher.launchFourPollenAction(),
                driveTo(BLUE_FLOWER_B_PICK_X,BLUE_FLOWER_B_PICK_Y, 180),
                intake.rampsShakeAction(),
                turnTo(190),
                //driveTo(drive,LAUNCH_B_X,LAUNCH_B_Y,LAUNCH_B_HEADING),
                launcher.launchFourPollenAction(2.5),
                driveTo(B_WAYPOINT_X,B_WAYPOINT_Y,270),
                driveTo(BLUE_FLOWER_A_LINE_X,BLUE_FLOWER_A_LINE_Y,270),
                driveTo(BLUE_FLOWER_A_PICK_X,BLUE_FLOWER_A_PICK_Y, 270),
                new ParallelAction(
                        driveTo(BLUE_FLOWER_A_LINE_X,-44,270),
                        checkAprilTag(SIDE_A_TAG_TIMEOUT_SECONDS,sideAReturnTag)
                ));

        Action finalOption = new SequentialAction(
                driveTo(LAUNCH_A_X,LAUNCH_A_Y,LAUNCH_A_HEADING),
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
