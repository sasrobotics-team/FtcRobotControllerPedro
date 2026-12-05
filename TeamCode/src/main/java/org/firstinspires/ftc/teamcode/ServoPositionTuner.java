package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * SERVO POSITION TUNER
 *
 * Use this to find the exact CLOSED_POS (door down) and OPEN_POS (door up)
 * numbers for ShooterHolderTeleOp.
 *
 * Controls (gamepad1):
 *   D-pad up / down     nudge position by 0.01 (fine)
 *   D-pad right / left  nudge position by 0.05 (coarse)
 *   A                   move BOTH servos
 *   X                   move LEFT servo only
 *   B                   move RIGHT servo only
 *   Y                   jump to 0.5 (middle of travel)
 *
 * Nothing moves until you press a button, so pressing INIT is safe.
 * The Driver Hub shows the position being sent. Write down the number
 * when the door is pointing straight down, and again when it points
 * straight up.
 */
@TeleOp(name = "Servo Position Tuner", group = "Test")
public class ServoPositionTuner extends LinearOpMode {

    // Keep this the same as in your main TeleOp. If you turn on the full
    // range here, turn it on there too, or your numbers won't match.

    Servo flower_right, flower_left;
    static final boolean USE_FULL_RANGE = false;
    double start = 0.5;
    boolean last_up = false;
    boolean last_down = false;
    double current = 0;
    static final double FINE_STEP = 0.01;
    static final double COARSE_STEP = 0.05;
    private double flower_position = 0.5;
    private boolean prevRightArrow = false;
    private boolean prevLeftArrow = false;



    @Override
    public void runOpMode() {



        flower_right = hardwareMap.get(Servo.class, "flower_right");
        flower_left = hardwareMap.get(Servo.class, "flower_left");

        flower_left.setDirection(Servo.Direction.REVERSE); // changed these
        flower_right.setDirection(Servo.Direction.FORWARD);

        waitForStart();

        while (opModeIsActive()) {
            boolean right_arrow = gamepad1.dpad_right;
            boolean left_arrow = gamepad1.dpad_left;



            if (right_arrow && !prevRightArrow) {
                flower_right.setPosition(flower_position);
                flower_left.setPosition(flower_position);
                flower_position += 0.02;
                flower_right.setPosition(flower_position);
                flower_left.setPosition(flower_position);
            }
            // Left arrow: move down by 0.01 per press
            if (left_arrow && !prevLeftArrow) {
                flower_right.setPosition(flower_position);
                flower_left.setPosition(flower_position);
                flower_position -= 0.02;
                flower_right.setPosition(flower_position);
                flower_left.setPosition(flower_position);
            }

            prevRightArrow = right_arrow;
            prevLeftArrow = left_arrow;



        double position = 0.5;
        String target = "BOTH";
        boolean started = false;

        // Previous button states, so each press counts once.
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;

        telemetry.addLine("Press PLAY, then a d-pad button to start moving.");
        telemetry.update();
        waitForStart();

        /*
        while (opModeIsActive()) {
            if (gamepad1.a) target = "BOTH";
            if (gamepad1.x) target = "LEFT";
            if (gamepad1.b) target = "RIGHT";

            boolean changed = false;
            if (gamepad1.dpad_up && !lastUp)       { position += FINE_STEP;   changed = true; }
            if (gamepad1.dpad_down && !lastDown)   { position -= FINE_STEP;   changed = true; }
            if (gamepad1.dpad_right && !lastRight) { position += COARSE_STEP; changed = true; }
            if (gamepad1.dpad_left && !lastLeft)   { position -= COARSE_STEP; changed = true; }
            if (gamepad1.y)                        { position = 0.5;          changed = true; }

            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;

            position = Math.max(0.0, Math.min(1.0, position));

            if (changed) {
                started = true;
                if (!target.equals("RIGHT")) left.setPosition(position);
                if (!target.equals("LEFT"))  right.setPosition(position);
            }

         */

            telemetry.addData("Range", USE_FULL_RANGE ? "full (300 deg)" : "SDK default (270 deg)");
            telemetry.addLine();
            telemetry.addLine("D-pad up/down = fine, left/right = coarse");
            telemetry.addLine("A = both, X = left only, B = right only, Y = 0.5");
            telemetry.addData("Flower position", flower_position);
            telemetry.update();
        }
    }
}