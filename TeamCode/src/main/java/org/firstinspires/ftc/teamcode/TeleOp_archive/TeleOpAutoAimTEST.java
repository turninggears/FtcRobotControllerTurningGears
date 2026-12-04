package org.firstinspires.ftc.teamcode;
import android.annotation.SuppressLint;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.hardware.ServoController;

import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.Acceleration;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDriveBiobuzz;
import org.firstinspires.ftc.teamcode.System.ColorSensors;
import org.firstinspires.ftc.teamcode.System.Intake;
import org.firstinspires.ftc.teamcode.System.Launcher;
import org.firstinspires.ftc.teamcode.System.Lights;
import org.firstinspires.ftc.teamcode.System.MatchSettings;
import org.firstinspires.ftc.teamcode.System.Vision;

import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;

@SuppressLint("DefaultLocale")
@TeleOp(name = "TeleOpAutoAimTEST", group = "Robot")
@Disabled
@Config

public class TeleOpAutoAimTEST extends OpMode {
    GoBildaPinpointDriver pinpoint;

    public static double TURN_SPEED = 0.5;
    public static double maxSpeed = 1.0;  // make this slower for outreaches
    // This declares the four drive chassis motors needed
    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;
    DcMotor intakeMotor;
    DcMotorEx launcherMotor;
    DcMotor turretMotor;
    Servo   launchTrigger;
    Servo   artifactStopper;
    RevBlinkinLedDriver blinkin;
    ServoController controlHubServoController;

    Object headingFromAutonomous;
    Object xFromAutonomous;
    Object yFromAutonomous;

    double launcherPower = 0;
    double launcherVelocity = 900;
    int intakeMotorMode = 0;
    double TICKS_PER_REV = 537.7;



    // This declares the IMU needed to get the current direction the robot is facing
    // TODO: change this to use the Pinpoint for localization
    // IMU imu;

    // TODO: add AutoAim variable declarations here

    String alliance = "red";
    boolean firstLoop = true;
    int xGoal      = -65;
    int yGoal      = 0;
    double dTurret = 3.0;
    int adjustV    = 0;
    int adjustAim  = 0;

    double bbx = 0.0;
    double bby = 0.0;
    double bbh = 0.0;

    double ROBOT_CENTER_X = 8.169;
    double ROBOT_CENTER_Y = 8.169;
    double startPosX = 63.831;
    double startPosY = 0;
    float theta;
    int drivemode;
    double Slow_Speed;
    double Med_Speed;
    double High_Speed;
    double Motor_Speed;
    float vertical;
    double pivot;
    float horizontal;
    Orientation angles;
    Acceleration gravity;

    NormalizedColorSensor colorSensor;
    float colorGain = 4;
    final float[] hsvValues = new float[3];

    @Override
    public void init() {
        //this assigns the motors for drive chassis based on name in control hub
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "FL Drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "FR Drive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "BL Drive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "BR Drive");
        intakeMotor     = hardwareMap.get(DcMotor.class, "intakemotor");
        launcherMotor   = hardwareMap.get(DcMotorEx.class,"launcher motor");
        turretMotor     = hardwareMap.get(DcMotor.class, "turretMotor");

        //this matches names of other motors in control hub to names created in beginning of this code
        controlHubServoController = hardwareMap.get(ServoController.class, "Control Hub");
        launchTrigger = hardwareMap.get(Servo.class,"launch trigger");
        artifactStopper = hardwareMap.get(Servo.class,"artifact stopper");
        blinkin = hardwareMap.get(RevBlinkinLedDriver.class, "blinkin");
        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.RED);

        telemetry=new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("=== TeleOpAutoAimTEST ===");

        // We need to test once chasis is done to make sure this is still correct direction for motors.
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcherMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        70,
                        1.5,
                        3,
                        0)
        );
        //if turret doesn't work get rid of these lines
          //turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //if turret doesn't work get rid of previous two lines
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        if (colorSensor instanceof SwitchableLight) {
            ((SwitchableLight)colorSensor).enableLight(true);
        }

        //turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
       /* this section is an example of creating pre set arm/motor position using encoder
        arm_down_position = 1;
        arm_mid_position = 655;
        arm_up_position = 940;
        Arm_Pickup_Position = 330;
        armMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        armMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        armMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        */

//        controlHubServoController.pwmEnable();

        /*imu = hardwareMap.get(IMU.class, "imu");
        // This needs to be changed to match the orientation on your robot
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.UP;

        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        imu.resetYaw();*/

        String xFromAutonomous = "x";
        String yFromAutonomous = "y";
        String headingFromAutonomous = "heading";

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        //pinpoint reset to zero its internal IMU and reset pose to (0,0,0)
        //testing without this line.....  pinpoint.resetPosAndIMU();
        //configure pinpoint pods
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED, //X pod direction
                GoBildaPinpointDriver.EncoderDirection.FORWARD   //Y pod direction
        );
        pinpoint.setOffsets(5.709,3.465, DistanceUnit.INCH);
       //Pose2D pose = new Pose2D(DistanceUnit.INCH, (ROBOT_CENTER_X + startPosX), (ROBOT_CENTER_Y + startPosY), AngleUnit.DEGREES, 90);//pinpoint.setPosition(pose);

        pinpoint.resetPosAndIMU();

        if (blackboard.containsKey(xFromAutonomous) && blackboard.containsKey(yFromAutonomous) && blackboard.containsKey(headingFromAutonomous)) {
            bbh = (double)(blackboard.get(headingFromAutonomous));
            bbx = (double)(blackboard.get(yFromAutonomous));
            bby = (double)(blackboard.get(xFromAutonomous))*-1.0;
            blackboard.clear();

            //pinpoint.setHeading((double)(blackboard.get(headingFromAutonomous)), AngleUnit.RADIANS);
            //pinpoint.setPosY((double)(blackboard.get(xFromAutonomous))*-1.0, DistanceUnit.INCH);
            //pinpoint.setPosX((double)(blackboard.get(yFromAutonomous)), DistanceUnit.INCH);
        } else {
            //pinpoint.setHeading(0.0, AngleUnit.DEGREES);
            //pinpoint.setPosY((ROBOT_CENTER_X + startPosX)*-1.0, DistanceUnit.INCH);
            //pinpoint.setPosX((ROBOT_CENTER_Y + startPosY), DistanceUnit.INCH);
        }

        //        pinpoint.setHeading(0.0, AngleUnit.DEGREES);
        pinpoint.update();

        if (alliance.equals("red")) {
            yGoal = 65;
        } else if (alliance.equals("blue")) {
            yGoal = -65;
        } else {
            yGoal = 0;
        }
        telemetry.addData("pinpoint x: ", pinpoint.getPosX(DistanceUnit.INCH));
        telemetry.addData("pinpoint y: ", pinpoint.getPosY(DistanceUnit.INCH));
        telemetry.addData("bot angle: ", pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.addData("alliance: ", alliance);

    }

    @Override
    //this is the code that runs once you press play put game play code in this section
    public void loop() {

        if(firstLoop){
//            pinpoint.setHeading(0.0, AngleUnit.DEGREES);
//            pinpoint.setPosY((ROBOT_CENTER_X + startPosX)*-1.0,DistanceUnit.INCH);
//            pinpoint.setPosX((ROBOT_CENTER_Y + startPosY),DistanceUnit.INCH);

            firstLoop=false;

            //if (blackboard.containsKey(xFromAutonomous) && blackboard.containsKey(yFromAutonomous) && blackboard.containsKey(headingFromAutonomous)) {
            if(bbx+bby+bbh != 0){
                //pinpoint.setHeading((double)(blackboard.get(headingFromAutonomous)), AngleUnit.RADIANS);
                //pinpoint.setPosY((double)(blackboard.get(xFromAutonomous))*-1.0, DistanceUnit.INCH);
                //pinpoint.setPosX((double)(blackboard.get(yFromAutonomous)), DistanceUnit.INCH);
                pinpoint.setHeading(Math.toDegrees(bbh)-90,AngleUnit.DEGREES);
                pinpoint.setPosY(bby, DistanceUnit.INCH);
                pinpoint.setPosX(bbx, DistanceUnit.INCH);
                blackboard.clear();

                if(bby > 0){
                    alliance = "red";
                    yGoal = 65;
                } else {
                    alliance = "blue";
                    yGoal = -65;
                }

            } else {
                pinpoint.setHeading(0.0, AngleUnit.DEGREES);
                pinpoint.setPosY((ROBOT_CENTER_X + startPosX)*-1.0, DistanceUnit.INCH);
                pinpoint.setPosX((ROBOT_CENTER_Y + startPosY), DistanceUnit.INCH);
            }

        }

        pinpoint.update();

        telemetry.addData("pinpoint x: ", pinpoint.getPosX(DistanceUnit.INCH));
        telemetry.addData("pinpoint y: ", pinpoint.getPosY(DistanceUnit.INCH));
        telemetry.addData("bot angle: ", pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.addData("alliance: ", alliance);



        colorSensor.setGain(colorGain);
        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        //update this and reactivate them if you want message to display on driver station
        double ticksPerSecond = launcherMotor.getVelocity();
        double rpm = (ticksPerSecond/TICKS_PER_REV) * 60;

        //This gives ticks of the turret motor's rotation.
        //double turretPosition = turretMotor.getCurrentPosition();
        //This converts the turretMotorPosition to an angle to the bot in degrees.
        //double turretAngle = (turretPosition % 1080)/3;

        double xBot = pinpoint.getPosY(DistanceUnit.INCH)*-1.0;
        double yBot = pinpoint.getPosX(DistanceUnit.INCH);

        double angleBotDeg = pinpoint.getHeading(AngleUnit.DEGREES);

        double xTurret = xBot - dTurret * Math.cos(Math.toRadians(angleBotDeg));
        double yTurret = yBot - dTurret * Math.sin(Math.toRadians(angleBotDeg));

        double dx = (xGoal - xTurret) *-1.0;
        double dy =  yGoal - yTurret;

        double angleGoalDeg = Math.toDegrees(Math.atan2(dx, dy));      //angle to goal from X
        double angleTurretDeg_raw = angleGoalDeg - angleBotDeg;        //angle to goal from X minus bot’s angle
        double angleTurretCurr = turretMotor.getCurrentPosition() / 3.0; //current turret position in degrees (degrees=ticks/3)
        double errorTurretDeg = Math.IEEEremainder(angleTurretDeg_raw - angleTurretCurr, 360.0); //shortest path
        double turret_unwrapped = angleTurretCurr + errorTurretDeg;    //target position

        //turretMotor.setPower(1.0);
        turretMotor.setTargetPosition((int)(1080-angleTurretDeg_raw * 3)+adjustAim-6);  //-3 for the right bias
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(1.0);

        //turretMotor.setTargetPosition((int)(turret_unwrapped * 3));  //move turret to target position (ticks=degrees*3)

        double dGoal = Math.hypot(dx, dy);  //distance from goal, needed for auto-launch power

        int minV = 860;
        int maxV = 960;
        int minD = 96;
        int maxD = 136;
        double DistRatio = (double)(maxV-minV)/(maxD-minD);

        if(launcherVelocity > 0)
        {launcherVelocity = minV + (dGoal-minD)*DistRatio + adjustV;}

        telemetry.addData("xBot: ", xBot);
      //telemetry.addData("x,y: ", xBot, yBot);
        telemetry.addData("yBot: ", yBot);
      //  telemetry.addData("xTurret: ", xTurret);
      //  telemetry.addData("yTurret: ", yTurret);
        //telemetry.addData("dx: ", dx);
        //telemetry.addData("dy: ", dy);
        telemetry.addData("angleGoalDeg: ", angleGoalDeg);
        telemetry.addData("angleTurretDeg_raw: ", angleTurretDeg_raw);
        telemetry.addData("angleBotDeg: ", angleBotDeg);
        telemetry.addData("errorTurretDeg: ", errorTurretDeg);
        telemetry.addData("turret_unwrapped: ", turret_unwrapped);
        telemetry.addData("angleTurretCurr: ", angleTurretCurr);
        telemetry.addData("dGoal: ", dGoal);
        telemetry.addData("launcherVelocity: ", launcherVelocity);

        // ***IF THE BOT'S LOCATION IS CONFUSED, hold both bumpers and press X to reset YAW.
        if (gamepad1.cross && gamepad1.rightBumperWasPressed() && gamepad1.leftBumperWasPressed()) {
            pinpoint.setHeading(0, AngleUnit.DEGREES);
        }

        //this is start of drive code
        // --- dynamic drive speed ---

        maxSpeed = gamepad1.right_bumper ? 0.3 : 1.0;

// --- drive control ---
        if (gamepad1.left_bumper) {
            drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        } else {
            driveFieldRelative(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }

//         If you press the left bumper, you get a drive from the point of view of the robot
//         (much like driving an RC vehicle)
        if (gamepad1.left_bumper) {
            drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        } else {
            driveFieldRelative(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }

        // telemetry.addData("Front Left drive power: ", frontLeftDrive.getPower());
        // telemetry.addData("Front Right drive power: ", frontRightDrive.getPower());
        // telemetry.addData("Back Left drive power: ", backLeftDrive.getPower());
        // telemetry.addData("Back Right drive power: ", backRightDrive.getPower());
//end of first drive code--

        //intake control code
        if (intakeMotorMode == 0) {
                intakeMotor.setPower(1);
                intakeMotorMode = 1;
        }
        if (gamepad2.rightBumperWasPressed()) {
            if(intakeMotor.getPower()!=0){
                intakeMotor.setPower(0);
            } else {
                intakeMotor.setPower(1);
            }
        }

        if (gamepad2.left_bumper) {
            if (intakeMotor.getPower() != 0) {
                intakeMotor.setPower(-1);
            } else {
                intakeMotor.setPower(1);
            }
        } else if(intakeMotor.getPower()!=0){
            intakeMotor.setPower(1);
        }

        //Launch trigger control
        if (gamepad2.cross && Math.abs(launcherVelocity - launcherMotor.getVelocity()) < 35) {
            launchTrigger.setPosition(.9);
            artifactStopper.setPosition(0);
        } else {
            launchTrigger.setPosition(0.3);
            artifactStopper.setPosition(.45);
        }

        //launcher manual control code
        if (gamepad2.triangleWasPressed()) {
            if(alliance.equals("red"))
              {alliance="blue";
               blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BLUE);
               yGoal = 65;}
            else
              {alliance="red";
               blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
               yGoal = -65;
              }

        } else if (gamepad2.squareWasPressed()) {
            launcherVelocity = 0;
        } else if (gamepad2.circleWasPressed()) {
            launcherVelocity = 960;
        }

        if (gamepad2.dpadUpWasPressed()) {
            adjustV += 20;
        }

        if (gamepad2.dpadDownWasPressed()) {
            adjustV -= 20;
        }

        if (launcherVelocity > 1200) {
            launcherVelocity = 1200;
        }

        //launcherMotor.setPower(Math.abs(launcherPower));
        launcherMotor.setVelocity(launcherVelocity);

        if (gamepad2.left_trigger > 0) {
            adjustAim = adjustAim - 1;
            // turretMotor.setPower(-.30 * gamepad2.left_trigger);
        } else if (gamepad2.right_trigger > 0) {
            adjustAim = adjustAim + 1;
            // turretMotor.setPower(.30 * gamepad2.right_trigger);
        } else {
        //    turretMotor.setPower(0);
        }

        telemetry.addData("launcher velocity: ", launcherMotor.getVelocity());
        //telemetry.addData("launcher power: ", launcherPower);
        //telemetry.addData("Launcher Velocity (ticks/s)", ticksPerSecond);
        //telemetry.addData("Launcher RPM", rpm);

        //telemetry.addData("turretMotor Position: ", turretPosition);
        //telemetry.addData("turret Angle: ", turretAngle);

        double rrr = colors.red * 256.0;
        double ggg = colors.green * 256.0;
        double bbb = colors.blue * 256.0;
        double avgColor = (rrr+ggg+bbb)/3.0;
        boolean isEmpty;
        if(avgColor > 2.2){
          isEmpty=false;
          if(alliance == "red") {
              blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
          } else {
              blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BLUE);
          }
         }
        else {
          isEmpty=true;
          blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BLACK);
        }

        telemetry.addData("Red", rrr);
        telemetry.addData("Green", ggg);
        telemetry.addData("Blue", bbb);
        telemetry.addData("isEmpty", isEmpty);
        telemetry.update();
    }


    // This routine drives the robot field relative
    private void driveFieldRelative(double forward, double right, double rotate) {
        // First, convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta -
                pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS));

        // Third, convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight =   r * Math.cos(theta);

        // Finally, call the drive method with robot relative forward and right amounts
        drive(newForward, newRight, rotate);
    }

    // Thanks to FTC16072 for sharing this code!!
    public void drive(double forward, double right, double rotate) {
        // This calculates the power needed for each wheel based on the amount of forward,
        // strafe right, and rotate
        double frontLeftPower  = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower  = forward + right - rotate;
        double backLeftPower   = forward - right + rotate;

        double maxPower = 1;


        // This is needed to make sure we don't pass > 1.0 to any wheel
        // It allows us to keep all of the motors in proportion to what they should
        // be and not get clipped
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        // We multiply by maxSpeed so that it can be set lower for outreaches
        // When a young child is driving the robot, we may not want to allow full
        // speed.
        frontLeftDrive.setPower(maxSpeed  * (frontLeftPower / maxPower));
        frontRightDrive.setPower(maxSpeed * (frontRightPower / maxPower));
        backLeftDrive.setPower(maxSpeed   * (backLeftPower / maxPower));
        backRightDrive.setPower(maxSpeed  * (backRightPower / maxPower));
        //telemetry.addData("speed", maxSpeed * (frontLeftPower / maxPower));
    }


    @Disabled
    @SuppressLint("DefaultLocale")
    @Config
    @TeleOp(group = "Test")
    public static class ArchiveTeleOp extends OpMode {

        // ========================================
        // DASHBOARD - AUTOMATIC AIM SETTINGS
        // ========================================

        public static double AUTO_AIM_KP = 0.025;
        public static double AUTO_AIM_MAX_TURN = 0.35;
        public static double AUTO_AIM_MIN_TURN = 0.1;

        public static double AUTO_AIM_OFFSET_DEGREES = 0.75;

        // Change to -1 if robot turns away
        // from the AprilTag instead of toward it.
        public static double AUTO_AIM_DIRECTION = 1.0;

        public static boolean AUTO_AIM_ENABLED = true;

        // ========================================
        // DASHBOARD - DISTANCE VELOCITY SETTINGS
        // ========================================

        public static boolean AUTO_VELOCITY_ENABLED = true;

        // Distance calibration points, inches.
        public static double DISTANCE_1 = 38;
        public static double DISTANCE_2 = 48.0;
        public static double DISTANCE_3 = 55.0;
        public static double DISTANCE_4 = 60.0;

        // Launcher Velocity Presets
        public static double VELOCITY_1 = 1175.0;
        public static double VELOCITY_2 = 1180.0;
        public static double VELOCITY_3 = 1210.0;
        public static double VELOCITY_4 = 1230.0;

        public static double BALL_ALPHA_THRESHOLD = 0.600;


        // ========================================
        // ROBOT SYSTEMS
        // ========================================

        private MecanumDriveBiobuzz drive;
        private Launcher launcher;
        private Intake intake;
        private Vision vision;

        private ColorSensors normalizedColorSensors;

        private Lights lights;

        private final String[] sensorColors = new String[4];
        private final double[] sensorHues = new double[4];
        private final double[] sensorAlphas = new double[4];
        private int pollenCount = 0;

        private boolean sensorFault;

        private String sensorFaultMessage;

        public static double RED_HUE_MAX = 40.0;
        public static double RED_HUE_HIGH_MIN = 340.0;

        public static double YELLOW_HUE_MIN = 70.0;
        public static double YELLOW_HUE_MAX = 120.0;

        public static double BLUE_HUE_MIN = 180.0;
        public static double BLUE_HUE_MAX = 260.0;

        // ========================================
        // DRIVING VARIABLES
        // ========================================

        private boolean fieldCentric = true;
        private boolean previousTriangle = false;
        private boolean previousSquare = false;
        private double headingOffset = 0.0;

        private boolean firstLoop = true;

    // ========================================
    // INTAKE CONTROL VARIABLES
    // ========================================

        // True = intake motors enabled
    // False = intake motors stopped
        private boolean intakeEnabled = true;

        // Tracks previous L2 trigger state
    // so it toggles only once per press
        private boolean previousIntakeToggleTrigger = false;


        // ========================================
        // LAUNCHER VELOCITY VARIABLES
        // ========================================

        // Last calculated velocity, initialized to 1180.
        private double baseTargetVelocity = 1180.0;

        // Driver adjustment applied to every calculation.
        private double velocityOffset = 0.0;

        // Adjustable through FTC Dashboard.
        public static double VELOCITY_OFFSET_STEP = 10.0;

        // ========================================
        // AIMING VARIABLES
        // ========================================

        private boolean aimingRequested = false;
        private boolean aimingActive = false;

        private Double aimCorrection = null;
        private Double targetDistance = null;

        private String aimStatus = "MANUAL";

        // ========================================
        // INITIALIZATION
        // ========================================

        @Override
        public void init() {

            telemetry = new MultipleTelemetry(
                    telemetry,
                    FtcDashboard.getInstance().getTelemetry()
            );

            drive = new MecanumDriveBiobuzz(
                    hardwareMap,
                    new Pose2d(0, 0, 0)
            );

            launcher = new Launcher(
                    hardwareMap,
                    telemetry
            );

            launcher.stopPollenLauncher();

            intake = new Intake(
                    hardwareMap,
                    telemetry
            );

            intake.stop();
            intake.rampsUp();

            vision = new Vision(hardwareMap);

            normalizedColorSensors = new ColorSensors(hardwareMap, BALL_ALPHA_THRESHOLD);

            lights = new Lights(hardwareMap);

           //Initial Launcher Velocity

            baseTargetVelocity = 1180.0;
            velocityOffset= 0.0;

            //Set Initial taget to 1180 ticks/sec
            // Set initial target to 1180 ticks/sec
            Launcher.LAUNCHER_VELOCITY = baseTargetVelocity;

            firstLoop = true;

            telemetry.addLine("BuildTeleOpV2 Initialized");
            telemetry.addData(
                    "Alliance",
                    MatchSettings.getAlliance()
            );
            telemetry.addLine(
                    "Gamepad1 Cross = Hold to Auto Aim"
            );
            telemetry.update();
        }

        // ========================================
        // ALLIANCE SELECTION DURING INIT
        // ========================================

        @Override
        public void init_loop() {

            // D-pad LEFT selects RED
            if (gamepad1.dpad_left) {
                MatchSettings.setAlliance(
                        MatchSettings.Alliance.RED
                );
            }

            // D-pad RIGHT selects BLUE
            if (gamepad1.dpad_right) {
                MatchSettings.setAlliance(
                        MatchSettings.Alliance.BLUE
                );
            }

            telemetry.addLine("");
            telemetry.addLine("===== ALLIANCE SELECTION =====");

            telemetry.addData(
                    "Selected Alliance",
                    MatchSettings.getAlliance()
            );

            telemetry.addLine("D-Pad LEFT = RED");
            telemetry.addLine("D-Pad RIGHT = BLUE");
            telemetry.addLine("Press START when ready");

            telemetry.update();
        }

        // ========================================
        // MAIN LOOP
        // ========================================

        @Override
        public void loop() {

            // ====================================
            // INITIAL START
            // ====================================

            if (firstLoop) {

                intakeEnabled = true;

                previousIntakeToggleTrigger =
                        gamepad2.left_trigger > 0.5;

                // Start both intake motors forward
                intake.start();

                // Start intake deflector
                intake.startDeflector();

                // Start pollen launcher
                launcher.startPollenLauncher();

                firstLoop = false;
            }

            // ====================================
            // UPDATE VISION
            // ====================================

            updateVisionData();

            // ====================================
            // GAMEPAD 1 - DRIVING
            // ====================================

            drive.updatePoseEstimate();

            double currentHeading =
                    drive.localizer.getPose()
                            .heading.toDouble();

            // Triangle - Field/Robot Centric
            if (gamepad1.triangle && !previousTriangle) {
                fieldCentric = !fieldCentric;
            }

            previousTriangle = gamepad1.triangle;

            // Square - Reset Field Heading
            if (gamepad1.square && !previousSquare) {
                headingOffset = currentHeading;
            }

            previousSquare = gamepad1.square;

            // Left stick translation
            double forward =
                    -gamepad1.left_stick_y;

            double strafe =
                    -gamepad1.left_stick_x;

            // Right stick manual rotation
            double turn =
                    -gamepad1.right_stick_x;

            // R1 - Half speed
            double speedMultiplier =
                    gamepad1.right_trigger_pressed ? 0.3 : 1.0;

            Vector2d driveVector =
                    new Vector2d(forward, strafe);

            // D-pad LEFT selects RED
            if (gamepad1.dpad_left) {
                MatchSettings.setAlliance(
                        MatchSettings.Alliance.RED
                );
            }

            // D-pad RIGHT selects BLUE
            if (gamepad1.dpad_right) {
                MatchSettings.setAlliance(
                        MatchSettings.Alliance.BLUE
                );
            }

            if (gamepad1.crossWasPressed()) {
                launcher.openPollenGate();
            }

            if (gamepad1.crossWasReleased()) {
                launcher.closePollenGate();
            }
            // ====================================
            // FIELD-CENTRIC CONVERSION
            // ====================================

            if (fieldCentric) {

                double driveHeading =
                        currentHeading - headingOffset;

                driveVector =
                        Rotation2d.fromDouble(-driveHeading)
                                .times(driveVector);
            }

            // ====================================
            // GAMEPAD 1 CROSS - AUTO AIM
            // ====================================

            aimingRequested = gamepad1.right_bumper;
            aimingActive = false;

            if (aimingRequested && AUTO_AIM_ENABLED) {

                if (aimCorrection != null) {

                    double adjustedAimCorrection = aimCorrection + AUTO_AIM_OFFSET_DEGREES;

                    turn = calculateAutoAimTurn(
                            adjustedAimCorrection
                    );

                    aimingActive = true;

                    if (Math.abs(adjustedAimCorrection)
                            <= Vision.AIM_TOLERANCE_DEGREES) {

                        aimStatus = "ALIGNED";

                    } else {

                        aimStatus = "AIMING";
                    }

                } else {

                    // No usable tag.
                    // Manual right-stick rotation
                    // remains available.
                    aimStatus = "NO VALID ALLIANCE TAG";
                }

            } else if (aimingRequested) {

                aimStatus = "AUTO AIM DISABLED";

            } else {

                aimStatus = "MANUAL";
            }

    // ====================================
    // LIGHT 1 - APRILTAG AIM STATUS
    // ====================================

            if (aimCorrection == null || !Double.isFinite(aimCorrection)) {

                // No valid alliance AprilTag detected
                lights.lightOff(0);

            } else if (Math.abs(aimCorrection + AUTO_AIM_OFFSET_DEGREES)
                    <= Vision.AIM_TOLERANCE_DEGREES) {

                // Correct alliance AprilTag detected and aligned
                lights.setColor(
                        MatchSettings.LightColors.LIGHT_GREEN, 0
                );

            } else {

                // Correct alliance AprilTag detected but not aligned
                lights.setColor(
                        MatchSettings.LightColors.LIGHT_YELLOW, 0
                );
            }

            // ====================================
            // APPLY DRIVE POWERS
            // ====================================

            drive.setDrivePowers(
                    new PoseVelocity2d(
                            driveVector.times(
                                    speedMultiplier
                            ),
                            turn * speedMultiplier
                    )
            );

            // ====================================
            // GAMEPAD 1 L1 - INTAKE RAMPS
            // ====================================

            if (gamepad1.leftBumperWasPressed()) {
                intake.rampsDown();
            }

            if (gamepad1.leftBumperWasReleased()) {
                intake.rampsUp();
            }

            // ====================================
            // GAMEPAD 2 - POLLEN GATE
            // ====================================

            // Cross - Hold pollen gate open
            if (gamepad2.crossWasPressed()) {
                launcher.openPollenGate();
            }

            if (gamepad2.crossWasReleased()) {
                launcher.closePollenGate();
            }

            // ====================================
            // GAMEPAD 2 - LAUNCHER CONTROLS
            // ====================================

            // Circle - Start launcher forward
            if (gamepad2.circleWasPressed()) {

                launcher.startPollenLauncher();
            }

            // Square - Reverse
            else if (gamepad2.squareWasPressed()) {

                launcher.reversePollenLauncher();
            }

            // Triangle - Stop
            else if (gamepad2.triangleWasPressed()) {

                launcher.stopPollenLauncher();
            }

            // D-Pad Up - Increase velocity offset by 10
            else if (gamepad2.dpadUpWasPressed()) {

                velocityOffset += VELOCITY_OFFSET_STEP;
            }

    // D-Pad Down - Decrease velocity offset by 10
            else if (gamepad2.dpadDownWasPressed()) {

                velocityOffset -= VELOCITY_OFFSET_STEP;
            }

            // ====================================
            // UPDATE LAUNCHER TARGET VELOCITY
            // ====================================

            updateLauncherVelocity();

            launcher.updatePollenLauncher();

    // ====================================
    // GAMEPAD 2 - INTAKE CONTROLS
    // ====================================

    // ====================================
    // L2 - TOGGLE BOTH INTAKES ON/OFF
    // ====================================

            boolean intakeToggleTrigger =
                    gamepad2.left_trigger > 0.5;

    // Toggle once each time L2 is pressed
            if (intakeToggleTrigger && !previousIntakeToggleTrigger) {

                intakeEnabled = !intakeEnabled;
            }

    // Remember L2 state for next loop
            previousIntakeToggleTrigger = intakeToggleTrigger;


    // ====================================
    // APPLY INTAKE MOTOR DIRECTIONS
    // ====================================

    // Intake disabled by L2
            if (!intakeEnabled) {

                intake.stop();

            }

    // R1 - Reverse BOTH motors while held
            else if (gamepad2.right_bumper) {

                intake.reverse();

            }

    // L1 - Reverse FRONT motor while held
            else if (gamepad2.left_bumper) {

                // Main intake forward
                intake.start();

                // Front intake reverse
                intake.reverseFrontIntake();

            }

    // Normal intake - BOTH motors forward
            else {

                intake.start();

            }

            //Deflector Button Control
            if (gamepad2.right_trigger > 0.5) {
                intake.reverseDeflector();
            } else {
                intake.startDeflector();
            }
            /* ========================================
         Update Color Sensor data
        ======================================== */
            // ========================================
    // UPDATE ALL FOUR COLOR SENSORS
    // ========================================

            for (int i = 0; i <= 3; i++) {

                NormalizedRGBA colors =
                        normalizedColorSensors.getNormalizedColors(i);

                double hue = JavaUtil.colorToHue(colors.toColor());

                String detectedColor =
                        ColorSensors.getColor(hue);

                /*telemetry.addLine("");
                telemetry.addData("===== SENSOR " + i + " =====", "");

                telemetry.addData("Sensor " + i + " Color", detectedColor);
                telemetry.addData("Sensor " + i + " Hue", "%.1f", hue);

                telemetry.addData("Sensor " + i + " Red", "%.3f", colors.red);
                telemetry.addData("Sensor " + i + " Green", "%.3f", colors.green);
                telemetry.addData("Sensor " + i + " Blue", "%.3f", colors.blue);
                telemetry.addData("Sensor " + i + " Alpha", "%.3f", colors.alpha);*/
            }

            readColorSensors();

    // ====================================
    // LIGHTS 2 AND 3 - POLLEN STATUS
    // ====================================

    // LIGHT 2 - Alliance color when sensor 0 detects pollen
            if (sensorAlphas[0] >= BALL_ALPHA_THRESHOLD) {

                lights.setColor(MatchSettings.getAlliance(), 1);

            } else {

                lights.lightOff(1);
            }

    // LIGHT 3 - Alliance color when all 4 sensors detect pollen
            if (sensorAlphas[0] >= BALL_ALPHA_THRESHOLD
                    && sensorAlphas[1] >= BALL_ALPHA_THRESHOLD
                    && sensorAlphas[2] >= BALL_ALPHA_THRESHOLD
                    && sensorAlphas[3] >= BALL_ALPHA_THRESHOLD) {

                lights.setColor(MatchSettings.getAlliance(), 2);

            } else {

                lights.lightOff(2);
            }
            // ====================================
            // TELEMETRY
            // ====================================

            updateTelemetry();
        }



        private String updateColorSensorData(int i) {
            NormalizedRGBA normalizedColors = normalizedColorSensors.getNormalizedColors(i);
            double hue = normalizedColorSensors.calculateHue(normalizedColors);
            return normalizedColorSensors.getColor(hue);
        }

        // ========================================
    // UPDATE APRILTAG DATA
    // ========================================

        private void updateVisionData() {

            aimCorrection = null;
            targetDistance = null;

            if (!vision.isCameraStreaming()) {
                return;
            }

            // Get aiming correction from the
            // currently selected alliance cluster.
            aimCorrection =
                    vision.getAllianceAimCorrection();

            // Get distance from pollen release
            // point to detected alliance cluster.
            targetDistance =
                    vision.getLauncherDistance();

            // Update target velocity whenever
            // a valid alliance tag is detected.
            if (AUTO_VELOCITY_ENABLED
                    && targetDistance != null
                    && Double.isFinite(targetDistance)
                    && targetDistance > 0.0) {

                baseTargetVelocity =
                        calculateVelocityForDistance(
                                targetDistance
                        );
            }

            // No valid tag:
            // Keep the previously calculated velocity.
        }

    // ========================================
    // CALCULATE AUTOMATIC TURN
    // ========================================

        private double calculateAutoAimTurn(
                double correctionDegrees) {

            if (Math.abs(correctionDegrees)
                    <= Vision.AIM_TOLERANCE_DEGREES) {

                return 0.0;
            }

            double turnPower =
                    correctionDegrees * AUTO_AIM_KP;

            // Clamp turn power.
            turnPower = Math.max(
                    -Math.abs(AUTO_AIM_MAX_TURN),
                    Math.min(
                            Math.abs(AUTO_AIM_MAX_TURN),
                            turnPower
                    )
            );

            // Optional minimum turning power.
            if (AUTO_AIM_MIN_TURN > 0.0
                    && Math.abs(turnPower)
                    < AUTO_AIM_MIN_TURN) {

                turnPower =
                        Math.copySign(
                                AUTO_AIM_MIN_TURN,
                                turnPower
                        );
            }

            return turnPower * AUTO_AIM_DIRECTION;
        }

        // ========================================
        // DISTANCE-BASED VELOCITY
        // ========================================

        private double calculateVelocityForDistance(
                double distance) {

            // Distance points must remain ordered:
            // DISTANCE_1 < DISTANCE_2
            // DISTANCE_2 < DISTANCE_3
            // DISTANCE_3 < DISTANCE_4

            if (distance <= DISTANCE_1) {
                return VELOCITY_1;
            }

            if (distance <= DISTANCE_2) {

                return interpolate(
                        distance,
                        DISTANCE_1,
                        DISTANCE_2,
                        VELOCITY_1,
                        VELOCITY_2
                );
            }

            if (distance <= DISTANCE_3) {

                return interpolate(
                        distance,
                        DISTANCE_2,
                        DISTANCE_3,
                        VELOCITY_2,
                        VELOCITY_3
                );
            }

            if (distance <= DISTANCE_4) {

                return interpolate(
                        distance,
                        DISTANCE_3,
                        DISTANCE_4,
                        VELOCITY_3,
                        VELOCITY_4
                );
            }

            return VELOCITY_4;
        }

        private double interpolate(
                double distance,
                double startDistance,
                double endDistance,
                double startVelocity,
                double endVelocity) {

            if (endDistance <= startDistance) {
                return startVelocity;
            }

            double fraction =
                    (distance - startDistance)
                            / (endDistance - startDistance);

            return startVelocity
                    + fraction
                    * (endVelocity - startVelocity);
        }

        // ========================================
        // APPLY LAUNCHER VELOCITY
        // ========================================
        private void updateLauncherVelocity() {

            // Calculate the final velocity using
            // the last AprilTag calculation plus
            // the driver's offset.

            double finalTargetVelocity =
                    Math.max(
                            0.0,
                            baseTargetVelocity + velocityOffset
                    );

            // Send final velocity to launcher.
            Launcher.LAUNCHER_VELOCITY = finalTargetVelocity;
        }

        // ========================================
        // TELEMETRY
        // ========================================

        private void updateTelemetry() {

            telemetry.addLine("");
            telemetry.addLine("===== BIOBUZZ V2 =====");

            telemetry.addData(
                    "Alliance",
                    MatchSettings.getAlliance()
            );

            /*telemetry.addData(
                    "Camera",
                    vision.isCameraStreaming()
                            ? "Streaming"
                            : "Not Streaming"
            );

             */

            telemetry.addData(
                    "Detected Cluster",
                    vision.getAllianceClusterName()
            );

            telemetry.addData(
                    "Alliance Tag Visible",
                    vision.isAllianceClusterVisible()
            );

            telemetry.addLine("");
            telemetry.addLine("===== AUTO AIM =====");

            telemetry.addData(
                    "Aim Button Held",
                    aimingRequested
            );

            telemetry.addData(
                    "Auto Aim Active",
                    aimingActive
            );

            telemetry.addData(
                    "Aim Status",
                    aimStatus
            );

            if (aimCorrection != null) {
                telemetry.addData(
                        "Aim Correction (deg)",
                        aimCorrection
                );
            }

            if (targetDistance != null) {
                telemetry.addData(
                        "Target Distance (in)",
                        targetDistance
                );
            }

            telemetry.addLine("");
            telemetry.addLine("===== LAUNCHER =====");


            /*telemetry.addData(
                    "Base Target Velocity",
                    baseTargetVelocity
            );

             */

            telemetry.addData(
                    "Velocity Offset",
                    "%+.0f",
                    velocityOffset
            );

            telemetry.addData(
                    "Final Target Velocity",
                    launcher.getPollenLauncherTargetVelocity()
            );

            telemetry.addData(
                    "Actual Launcher Velocity",
                    launcher.getPollenLauncherVelocity()
            );

           /* telemetry.addLine("");
            telemetry.addLine("===== DRIVING =====");

            telemetry.addData(
                    "Drive Mode",
                    fieldCentric
                            ? "Field Centric"
                            : "Robot Centric"
            );

            */

            telemetry.addData(
                    "Robot Heading (deg)",
                    Math.toDegrees(
                            drive.localizer.getPose().heading.toDouble()
                    )
            );

          /*  telemetry.addLine("");
            telemetry.addLine("GAMEPAD 1:");
            telemetry.addLine("Cross = Hold Auto Aim");
            telemetry.addLine("Triangle = Field/Robot Centric");
            telemetry.addLine("Square = Reset Heading");
            telemetry.addLine("R1 = 50% Speed");
            telemetry.addLine("L1 = Hold Ramps Down");

           */

            telemetry.update();
        }

        // ========================================
        // STOP - SAFETY
        // ========================================

        @Override
        public void stop() {

            if (launcher != null) {
                launcher.stopPollenLauncher();
            }

            if (drive != null) {

                drive.setDrivePowers(
                        new PoseVelocity2d(
                                new Vector2d(0, 0),
                                0
                        )
                );
            }

            if (intake != null) {
                intake.stop();
                intake.startDeflector();
            }

            if (vision != null) {
                vision.close();
            }

    // Turn off all lights when TeleOp stops
            if (lights != null) {
                lights.lightOff(0);
                lights.lightOff(1);
                lights.lightOff(2);
            }


        }

        private void readColorSensors() {

            pollenCount = 0;
            sensorFault = false;
            sensorFaultMessage = "";

            for (int i = 0; i < 4; i++) {

                try {

                    NormalizedRGBA colors =
                            normalizedColorSensors.getNormalizedColors(i);

                    double hue =
                            normalizedColorSensors.calculateHue(colors);

                    sensorHues[i] = hue;
                    sensorAlphas[i] = colors.alpha;

                    if (!Double.isFinite(colors.alpha)
                            || !Double.isFinite(hue)) {
                        throw new IllegalStateException("invalid reading");
                    }

                    String color = "empty";

                    if (colors.alpha >= BALL_ALPHA_THRESHOLD) {

                        if (hue <= RED_HUE_MAX
                                || hue >= RED_HUE_HIGH_MIN) {

                            color = "red";

                        } else if (hue >= YELLOW_HUE_MIN
                                && hue <= YELLOW_HUE_MAX) {

                            color = "yellow";

                        } else if (hue >= BLUE_HUE_MIN
                                && hue <= BLUE_HUE_MAX) {

                            color = "blue";

                        } else {

                            color = "unknown";
                        }
                    }

                    sensorColors[i] = color;

                    if ("yellow".equals(color)) {
                        pollenCount++;
                    }

                } catch (Exception e) {

                    sensorColors[i] = "FAULT";
                    sensorHues[i] = Double.NaN;
                    sensorAlphas[i] = Double.NaN;

                    sensorFault = true;

                    sensorFaultMessage =
                            "Sensor " + i + ": " + e.getMessage();
                }
            }
        }
    }
}
