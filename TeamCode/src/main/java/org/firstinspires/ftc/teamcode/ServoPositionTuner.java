package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.Locale;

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
    double start = 0.8;
    boolean last_up = false;
    boolean last_down = false;
    double current = 0;
    static final double FINE_STEP = 0.01;
    static final double COARSE_STEP = 0.05;

    @Override
    public void runOpMode() {
        hand = hardwareMap.get(Servo.class, "hand");


        waitForStart();

        while (opModeIsActive()) {
            hand.setPosition(start);

            last_up = gamepad1.dpad_up;
            last_down = gamepad1.dpad_down;

            if(gamepad1.dpad_up && !last_up){
                current = hand.getPosition();
                hand.setPosition(current + 0.05);
            }

            if(gamepad1.dpad_down && !last_down){
                current = hand.getPosition();
                hand.setPosition(current - 0.05);
            }


        /*if (USE_FULL_RANGE) {
            ((ServoImplEx) left).setPwmRange(new PwmRange(500, 2500));
            ((ServoImplEx) right).setPwmRange(new PwmRange(500, 2500));
        }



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
            telemetry.update();
        }
    }
}