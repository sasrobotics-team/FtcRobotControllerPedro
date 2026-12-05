package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


@TeleOp(name = "TeleOpInitial2627", group = "Drive")
public class TeleOpInitial2627 extends OpMode {

    DcMotor front_left, front_right, back_left, back_right;
    DcMotorEx shooter, intake;
    IMU imu;

    Servo shooter_gate, hand, shooter_hood, intake_holder_right, intake_holder_left;

    double intake_holder_closed = 0.87; // 0.13;
    double intake_holder_open = 0.91; // 0.09;
    double hand_closed = 0.5;
    double hand_open = 0.35;
    double shooter_hood_start = 0.3;

    double START_POS = 0.45;
    double MOVED_POS = 0.62;   // about 45° from start


    // 5 speed levels — left bumper = slower, right bumper = faster
    private static final double[] SPEED_MODES = {0.25, 0.40, 0.60, 0.80, 1.00};
    private static final String[] SPEED_LABELS = {"25%", "40%", "60%", "80%", "100%"};
    // private int speedIndex = 2; // default 60%

    // Front-right motor runs faster than the others on this chassis.
    // Reduce its output by this factor to keep the robot tracking straight.
    // Tune FR_SCALE down (e.g. 0.90) until driving straight feels true.
    private static final double FR_SCALE = 0.93;

    // Headless (field-centric) mode — toggled by B, heading reset by Y
    private boolean headlessMode = false;
    private boolean prevLeftArrow = false;
    private boolean prevRightArrow = false;


    private boolean prevLeftBumper = false;

    double shooter_hood_position = 0.76;
    boolean prevA = false;
    boolean prevX = false;
    boolean prevB = false;
    boolean prevY = false;
    boolean intakeOn = false;
//    boolean handOpen = false;
    boolean shooterOn = false;


    @Override
    public void init() {
        front_left = hardwareMap.get(DcMotor.class, "front_left");
        front_right = hardwareMap.get(DcMotor.class, "front_right");
        back_left = hardwareMap.get(DcMotor.class, "back_left");
        back_right = hardwareMap.get(DcMotor.class, "back_right");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake_holder_right = hardwareMap.get(Servo.class, "intake_holder_right");
        intake_holder_left = hardwareMap.get(Servo.class, "intake_holder_left");
        shooter_gate = hardwareMap.get(Servo.class, "shooter_gate");
        shooter_hood = hardwareMap.get(Servo.class, "shooter_hood");
        hand = hardwareMap.get(Servo.class, "hand");



        // Motor directions
        front_left.setDirection(DcMotor.Direction.FORWARD);
        back_left.setDirection(DcMotor.Direction.FORWARD);
        front_right.setDirection(DcMotor.Direction.REVERSE);
        back_right.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.FORWARD);

        // Brake on zero power — hard stop when sticks are released
        front_left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        front_right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        back_left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        back_right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Encoder-regulated velocity (RUN_USING_ENCODER uses the PID controller
        // built into the motor driver hub so all four wheels hold their set speed
        // independently — this also helps compensate for the FR motor variance)
        front_left.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_right.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        back_left.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        back_right.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake_holder_left.setDirection(Servo.Direction.REVERSE); // changed these
        intake_holder_right.setDirection(Servo.Direction.FORWARD);


        // IMU — built into the REV Control Hub.
        // Adjust logoFacingDirection / usbFacingDirection to match how your
        // Control Hub is physically mounted on the robot.
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters imuParams = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(imuParams);
        imu.resetYaw();

        intake_holder_right.setPosition(intake_holder_closed);
        intake_holder_left.setPosition(intake_holder_closed);
        shooter_gate.setPosition(START_POS);
        shooter_hood.setPosition(shooter_hood_start);
        hand.setPosition(hand_closed);

        telemetry.addData("Status", "Initialized — waiting for start");
        telemetry.update();
    }

    public void start() {

    }

    @Override
    public void loop() {

        intake_holder_right.setPosition(intake_holder_open);
        intake_holder_left.setPosition(intake_holder_open);

        boolean aPressed = gamepad1.a;
        boolean xPressed = gamepad1.x;
        boolean leftBumper = gamepad1.leftBumperWasPressed();

        boolean right_arrow = gamepad1.dpad_right;
        boolean left_arrow = gamepad1.dpad_left;
        double shooter_velocity = shooter.getVelocity();



        // Right arrow: move up by 0.01 per press
        if (right_arrow && !prevRightArrow) {
            shooter_hood.setPosition(shooter_hood_position);
            shooter_hood_position += 0.02;
            shooter_hood.setPosition(shooter_hood_position);
        }
        // Left arrow: move down by 0.01 per press
        if (left_arrow && !prevLeftArrow) {
            shooter_hood.setPosition(shooter_hood_position);
            shooter_hood_position -= 0.02;
            shooter_hood.setPosition(shooter_hood_position);
        }


        prevRightArrow = right_arrow;
        prevLeftArrow = left_arrow;


        if (gamepad1.right_trigger > 0.5) {
            shooter_gate.setPosition(MOVED_POS);
            intakeOn = true;
            if (intakeOn) {
                intake.setVelocity(2000);
            }
        } else {
            shooter_gate.setPosition(START_POS);
        }

        if (gamepad1.right_bumper) {
            hand.setPosition(hand_open);
        } else {
            hand.setPosition(hand_closed);
        }

        if (aPressed && !prevA) {
            intakeOn = !intakeOn;
        }
        if (intakeOn) {
            intake.setVelocity(2000); // ** Renn modified intake speed **
        } else {
            intake.setVelocity(0);
        }

        prevA = aPressed;

        if(xPressed && !prevX) {
            intake.setDirection(DcMotor.Direction.REVERSE);
        } else {
            intake.setDirection(DcMotor.Direction.FORWARD);
        }

        prevX = xPressed;

        // ── SHOOTER (dpad_down = on, dpad_up = off) ───────────────────────────
        if (gamepad1.dpad_down) {
            shooterOn = true;
            shooter_hood.setPosition(shooter_hood_position);
        }
        if (gamepad1.dpad_up) {
            shooterOn = false;
        }

        if (shooterOn) {
            shooter.setVelocity(-1500);
        } else {
            shooter.setVelocity(0);
        }


        // ── HEADLESS TOGGLE (B) & HEADING RESET (Y) ───────────────────────────
        boolean bPressed = gamepad1.b;
        boolean yPressed = gamepad1.y;

        if (bPressed && !prevB) {
            headlessMode = !headlessMode;
        }
        if (yPressed && !prevY) {
            imu.resetYaw(); // re-zero "forward" to current robot facing
        }

        prevB = bPressed;
        prevY = yPressed;

        /*prevB = bPressed;
        prevY = yPressed;

        // ── SPEED CONTROL ─────────────────────────────────────────────────────
        boolean leftBumper = gamepad1.left_bumper;
        boolean rightBumper = gamepad1.right_bumper;

        if (leftBumper && !prevLeftBumper) {
            speedIndex = Math.max(0, speedIndex - 1);
        }
        if (rightBumper && !prevRightBumper) {
            speedIndex = Math.min(SPEED_MODES.length - 1, speedIndex + 1);
        }

        prevLeftBumper = leftBumper;
        prevRightBumper = rightBumper;

        double speedMultiplier = SPEED_MODES[speedIndex];

        */

        // ── INPUTS ────────────────────────────────────────────────────────────
        double x = gamepad1.left_stick_x;   // strafe
        double y = -gamepad1.left_stick_y;    // forward/back (sign flipped to match current motor directions)
        double rx = gamepad1.right_stick_x;  // rotation

        // Dead zone — prevents motor chatter when sticks sit slightly off-center
        if (Math.abs(x) < 0.05) x = 0;
        if (Math.abs(y) < 0.05) y = 0;
        if (Math.abs(rx) < 0.05) rx = 0;

        // ── FIELD-CENTRIC ROTATION ─────────────────────────────────────────────
        // When headless mode is active, rotate the stick vector by the robot's
        // current yaw so pushing "up" always means field-forward regardless of
        // which way the robot is facing.
        double driveX = x;
        double driveY = y;

        if (headlessMode) {
            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            // Rotate input vector opposite to robot heading
            driveX = x * Math.cos(-heading) - y * Math.sin(-heading);
            driveY = x * Math.sin(-heading) + y * Math.cos(-heading);
        }

        // ── MECANUM KINEMATICS ────────────────────────────────────────────────
        // Standard axial / lateral / yaw mixing:
        //   front_left  = +y + x + rx
        //   front_right = +y - x - rx
        //   back_left   = +y - x + rx
        //   back_right  = +y + x - rx
        double fl = driveY + driveX + rx;
        double fr = driveY - driveX - rx;
        double bl = driveY - driveX + rx;
        double br = driveY + driveX - rx;

        // Normalize so no value exceeds 1.0
        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        if (max > 1.0) {
            fl /= max;
            fr /= max;
            bl /= max;
            br /= max;
        }

        // Apply front-right hardware correction before scaling
        fr *= FR_SCALE;

        // Apply speed multiplier
        //fl *= speedMultiplier;
        //fr *= speedMultiplier;
        //bl *= speedMultiplier;
        //br *= speedMultiplier;

        // ── DRIVE OUTPUT ──────────────────────────────────────────────────────
        if (x == 0 && y == 0 && rx == 0) {
            // Explicit zero lets BRAKE behavior take over immediately
            front_left.setPower(0);
            front_right.setPower(0);
            back_left.setPower(0);
            back_right.setPower(0);
        } else {
            front_left.setPower(fl);
            front_right.setPower(fr);
            back_left.setPower(bl);
            back_right.setPower(br);
        }

        // ── TELEMETRY ─────────────────────────────────────────────────────────
        double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        telemetry.addData("Trigger", gamepad1.right_trigger);
        telemetry.addData("Shooter gate pos", shooter_gate.getPosition());
        telemetry.addData("Shooter holder RIGHT", intake_holder_right.getPosition());
        telemetry.addData("Shooter holder LEFT", intake_holder_left.getPosition());
        telemetry.addData("Shooter velocity", shooter_velocity);
        telemetry.addData("Mode", headlessMode ? "HEADLESS (field-centric)" : "ROBOT-centric");
        telemetry.addData("Heading", "%.1f°  (Y = reset)", headingDeg);
//        telemetry.addData("Mode", headlessMode ? "HEADLESS (field-centric)" : "ROBOT-centric");
//        telemetry.addData("Heading", "%.1f°  (Y = reset)", headingDeg);
//        telemetry.addData("Speed", "[ LB ] " + SPEED_LABELS[speedIndex]
//                + " [ RB ]  (" + (speedIndex + 1) + "/5)");
//        telemetry.addData("FL / FR", "%.2f  /  %.2f", fl, fr);
//        telemetry.addData("BL / BR", "%.2f  /  %.2f", bl, br);
//        telemetry.addData("Enc FL/FR", "%d  /  %d",
//                front_left.getCurrentPosition(), front_right.getCurrentPosition());
//        telemetry.addData("Enc BL/BR", "%d  /  %d",
//                back_left.getCurrentPosition(), back_right.getCurrentPosition());
//        telemetry.addData("Intake vel", intake.getVelocity());
//        telemetry.addData("Intake pos", intake.getCurrentPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        front_left.setPower(0);
        front_right.setPower(0);
        back_left.setPower(0);
        back_right.setPower(0);
    }
}

