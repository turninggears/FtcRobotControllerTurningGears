
package org.firstinspires.ftc.teamcode.System;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Intake {

    public static double INTAKE_POWER = 1.0;
    public static double FRONT_INTAKE_POWER = 1.0;
    public  static double DEFLECTOR_POWER = 1.0;

    public static double RAMP_UP = 0.80;
    public static double RAMP_DOWN = 0.1;

    public static double RAMP_SHAKE = 0.3;

    Servo rightRamp;
    Servo leftRamp;

    DcMotorEx intakeMotor;
    DcMotorEx frontIntakeMotor;

    DcMotorEx deflectorMotor;


    //new 11/3
    private boolean frontIntakeReversed = false;
    private boolean intakeRunning = false;
    //end new 11/3

    Telemetry telemetry;

    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {

        this.telemetry = telemetry;

        // Main intake motor
        intakeMotor = hardwareMap.get(
                DcMotorEx.class, "Intake Motor");

        intakeMotor.setDirection(
                DcMotorEx.Direction.FORWARD);

        intakeMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        //Deflector Motor
        deflectorMotor = hardwareMap.get(DcMotorEx.class, "Deflector Motor");

        deflectorMotor.setDirection(DcMotorEx.Direction.REVERSE);

        deflectorMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        deflectorMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        deflectorMotor.setPower(0);



        // Front intake motor
        frontIntakeMotor = hardwareMap.get(
                DcMotorEx.class, "Front Intake");

        frontIntakeMotor.setDirection(
                DcMotorEx.Direction.REVERSE);

        frontIntakeMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        frontIntakeMotor.setPower(0);

        // Ramp servos
        rightRamp = hardwareMap.get(
                Servo.class, "Right Ramp");

        leftRamp = hardwareMap.get(
                Servo.class, "Left Ramp");

        rightRamp.setDirection(Servo.Direction.REVERSE);
        leftRamp.setDirection(Servo.Direction.FORWARD);

        rightRamp.scaleRange(RAMP_DOWN, RAMP_UP);
        leftRamp.scaleRange(RAMP_DOWN, RAMP_UP);

        // Default both ramps up
        rampsUp();
    }

    // =====================================
    // MAIN INTAKE MOTOR
    // =====================================

    public void start() {
        intakeRunning = true;
        frontIntakeReversed = false;

        intakeMotor.setPower(-INTAKE_POWER);
        frontIntakeMotor.setPower(FRONT_INTAKE_POWER);
    }

    public void stop() {
        intakeRunning = true;
        intakeMotor.setPower(0);
        frontIntakeMotor.setPower(0);
    }

    public void reverse() {
        intakeRunning = true;
        frontIntakeReversed = true;

        intakeMotor.setPower(INTAKE_POWER);
        frontIntakeMotor.setPower(-FRONT_INTAKE_POWER);
    }

    // =====================================
// DEFLECTOR MOTOR
// =====================================

    public void startDeflector() {
        deflectorMotor.setPower(DEFLECTOR_POWER);
    }

    public void reverseDeflector() {
        deflectorMotor.setPower(-DEFLECTOR_POWER);
    }

    public void stopDeflector() {
        deflectorMotor.setPower(0);
    }

    // =====================================
    // FRONT INTAKE MOTOR
    // =====================================

    public void startFrontIntake() {

        frontIntakeReversed = false;
        frontIntakeMotor.setPower(FRONT_INTAKE_POWER);
    }

    public void reverseFrontIntake() {

        frontIntakeReversed = true;//   11/3
        frontIntakeMotor.setPower(-FRONT_INTAKE_POWER);
    }

    public void stopFrontIntake() {

        frontIntakeMotor.setPower(0);
    }

    public void restoreFrontIntake(){
        frontIntakeReversed = false;

        if(intakeRunning){
            frontIntakeMotor.setPower(FRONT_INTAKE_POWER);
        }
    }

    // =====================================
// DIRECT MOTOR CONTROL FOR TELEOP
// =====================================

//  1 = Forward
// -1 = Reverse
//  0 = Stopped

    public void setIntakeDirections(
            int mainDirection,
            int frontDirection) {

        // Main intake motor
        intakeMotor.setPower(
                -INTAKE_POWER * mainDirection
        );

        // Front intake motor
        frontIntakeMotor.setPower(
                FRONT_INTAKE_POWER * frontDirection
        );

        // Update internal tracking
        intakeRunning = mainDirection != 0;
        frontIntakeReversed = frontDirection < 0;
    }

    // =====================================
// DIRECT DEFLECTOR CONTROL FOR TELEOP
// =====================================

//  1 = Forward
// -1 = Reverse
//  0 = Stopped

    public void setDeflectorDirection(int direction) {
        deflectorMotor.setPower(
                DEFLECTOR_POWER * direction
        );
    }

    // =====================================
    // MAIN INTAKE ACTIONS
    // =====================================

    public Action startIntakeAction() {
        return packet -> {
            start();
            return false;
        };
    }

    public Action stopIntakeAction() {
        return packet -> {
            stop();
            return false;
        };
    }

    public Action reverseIntakeAction() {
        return packet -> {
            reverse();
            return false;
        };
    }

    // =====================================
    // FRONT INTAKE ACTIONS
    // =====================================

    public Action startFrontIntakeAction() {
        return packet -> {
            startFrontIntake();
            return false;
        };
    }

    public Action reverseFrontIntakeAction() {
        return packet -> {
            reverseFrontIntake();
            return false;
        };
    }

    public Action stopFrontIntakeAction() {
        return packet -> {
            stopFrontIntake();
            return false;
        };
    }

    // =====================================
// DEFLECTOR MOTOR ACTIONS
// =====================================

    public Action startDeflectorAction() {
        return packet -> {
            startDeflector();
            return false;
        };
    }

    public Action reverseDeflectorAction() {
        return packet -> {
            reverseDeflector();
            return false;
        };
    }

    public Action stopDeflectorAction() {
        return packet -> {
            stopDeflector();
            return false;
        };
    }
    // =====================================
    // RAMP ACTIONS
    // =====================================

    public Action rampsUpAction() {
        return packet -> {
            rampsUp();
            return false;
        };
    }

    public Action rampsDownAction() {
        return packet -> {
            rampsDown();
            return false;
        };
    }

    // =====================================
    // RAMP CONTROL
    // =====================================

    public void rampsUp() {
        rightRamp.setPosition(RAMP_UP);
        leftRamp.setPosition(RAMP_UP);
        stopDeflector();
    }

    public void rampsDown() {
        rightRamp.setPosition(RAMP_DOWN);
        leftRamp.setPosition(RAMP_DOWN);
        startDeflector();
    }

    public Action rampsShakeAction() {
        return new SequentialAction(
                startDeflectorAction(),
                packet -> {
                    rightRamp.setPosition(RAMP_SHAKE);
                    leftRamp.setPosition(RAMP_SHAKE);
                    return false;
                },
                new SleepAction(0.05),
                packet -> {
                    rampsDown();
                    return false;
                },
                new SleepAction(0.05),
                packet -> {
                    rightRamp.setPosition(RAMP_SHAKE);
                    leftRamp.setPosition(RAMP_SHAKE);
                    return false;
                },
                new SleepAction(0.05),
                packet -> {
                    rampsDown();
                    return false;
                },
                new SleepAction(0.05),
                packet -> {
                    rightRamp.setPosition(RAMP_SHAKE);
                    leftRamp.setPosition(RAMP_SHAKE);
                    return false;
                },
                new SleepAction(0.05),
                packet -> {
                    rampsDown();
                    return false;
                }
        );
    }
}
