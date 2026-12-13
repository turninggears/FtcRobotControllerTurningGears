package org.firstinspires.ftc.teamcode.Autonomous.NextGenAuto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.SequentialAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.System.MatchSettings;

@Config
@Autonomous(group = "NextGenAuto")
public class Red_Park_Only extends MainAuto {

    Action parkOnlyPause = new SequentialAction(

            waitSeconds(25)
    );

    //AUTONOMOUS SPECIFIC SETTINGS

    @Override
    protected void configureAuto() {
        alliance = MatchSettings.Alliance.RED;
        startParkOnly();//change if left side
        parkLeft();//change if on left side
    }


    @Override
    protected Action buildSequence() {

        return new SequentialAction(
                parkOnlyPause,
                park()

        );
    }
}
