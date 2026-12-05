package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp(name = "ShooterTest", group = "Test")
public class ShooterTest extends OpMode {


    DcMotorEx shooter, intake;


    Servo shooter_gate, shooter_hood;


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

    private boolean prevRightBumper = false;

    double shooter_hood_position = 0.76;
    boolean prevA = false;
    boolean prevX = false;
    boolean prevB = false;
    boolean prevY = false;
    boolean intakeOn = false;
    boolean handOpen = false;
    boolean shooterOn = false;


    @Override
    public void init() {

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        shooter_gate = hardwareMap.get(Servo.class, "shooter_gate");
        shooter_hood = hardwareMap.get(Servo.class, "shooter_hood");



        // Motor directions

        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.FORWARD);

        // Brake on zero power — hard stop when sticks are released

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Encoder-regulated velocity (RUN_USING_ENCODER uses the PID controller
        // built into the motor driver hub so all four wheels hold their set speed
        // independently — this also helps compensate for the FR motor variance)

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_gate.setPosition(START_POS);    // starting point for servo



        // IMU — built into the REV Control Hub.
        // Adjust logoFacingDirection / usbFacingDirection to match how your
        // Control Hub is physically mounted on the robot.


        telemetry.addData("Status", "Initialized — waiting for start");
        telemetry.update();
    }

    public void start() {

        shooter_gate.setPosition(START_POS);
        shooter_hood.setPosition(shooter_hood_start);

    }

    @Override
    public void loop() {



        boolean aPressed = gamepad1.a;
        boolean xPressed = gamepad1.x;
        boolean rightBumper = gamepad1.rightBumperWasPressed();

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

        if(rightBumper && !prevRightBumper) {
            handOpen = !handOpen;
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
            shooter.setVelocity(-1600);
        } else {
            shooter.setVelocity(0);
        }



        telemetry.addData("Trigger", gamepad1.right_trigger);
        telemetry.addData("Shooter gate pos", shooter_gate.getPosition());

        telemetry.addData("Shooter velocity", shooter_velocity);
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


}

