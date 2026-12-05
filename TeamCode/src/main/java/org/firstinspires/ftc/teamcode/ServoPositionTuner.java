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

    Servo hand;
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
        hand = hardwareMap.get(Servo.class, "hand");

        double hand_closed = 0.5;
        double hand_open = 0.35;
        double position = hand_closed;

        hand.setPosition(position);

        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;

        telemetry.addLine("Press PLAY, then use the d-pad.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Each press moves one step, no matter how long you hold the button
            if (gamepad1.dpad_up && !lastUp)       position += FINE_STEP;
            if (gamepad1.dpad_down && !lastDown)   position -= FINE_STEP;
            if (gamepad1.dpad_right && !lastRight) position += COARSE_STEP;
            if (gamepad1.dpad_left && !lastLeft)   position -= COARSE_STEP;
            if (gamepad1.y) position = 0.5;
            if (gamepad1.a) position = hand_closed;
            if (gamepad1.b) position = hand_open;

            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;

            position = Math.max(0.0, Math.min(1.0, position)); // keep it between 0 and 1
            hand.setPosition(position);

            telemetry.addLine("D-pad up/down = 0.01, left/right = 0.05");
            telemetry.addLine("Y = 0.5, A = closed, B = open");
            telemetry.addData("Hand position", "%.2f", position);
            telemetry.update();
        }
    }

}