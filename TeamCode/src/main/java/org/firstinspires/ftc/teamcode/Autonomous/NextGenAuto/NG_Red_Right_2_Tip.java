package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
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
    }


    @Override
    protected Action buildSequence() {
        Action opening = new SequentialAction(
                launcher.startPollenLauncherAction(),
                setLauncherVelocity(1190),
                intake.startIntakeAction(),
                driveTo(drive, )
        );
        //Add Sequences here


        //===============================
        //AUTONOMOUS EXECUTION ORDER
        //===============================

        return new SequentialAction(
                opening

        );
    }
}
