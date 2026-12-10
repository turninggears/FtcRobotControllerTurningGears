package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.SequentialAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.System.MatchSettings;

@Disabled
@Config
@Autonomous(group = "NextGenAuto")
public class AutoTemplate extends MainAuto {

    //AUTONOMOUS SPECIFIC SETTINGS

    @Override
    protected void configureAuto() {
        alliance = MatchSettings.Alliance.RED;
        startRight();//change if left side
        parkRight();//change if left side
        AUTO_VELOCITY_ENABLED = true;
        CONTINUOUS_AUTO_VELOCITY = true;
    }


    @Override
    protected Action buildSequence() {

        Action opening = new SequentialAction(
                launcher.startPollenLauncherAction(),
                setLauncherVelocity(1190),
                intake.startIntakeAction()
        );

        //===============================
        //AUTONOMOUS EXECUTION ORDER
        //===============================

        return new SequentialAction(
                opening,
                park()

        );
    }
}
