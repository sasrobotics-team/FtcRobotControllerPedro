package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Shooter Holder Test", group = "Test")
public class ShooterHolderTest extends LinearOpMode {

    // Tune these two numbers on your robot (see notes at the bottom).
    static final double CLOSED_POS = 0.0;
    static final double OPEN_POS   = 0.5;

    private Servo holderLeft;
    private Servo holderRight;

    private boolean doorOpen = false;
    private boolean lastLeftBumper = false;

    @Override
    public void runOpMode() {
        holderLeft  = hardwareMap.get(Servo.class, "shooter_holder_left");
        holderRight = hardwareMap.get(Servo.class, "shooter_holder_right");

        // The servos face each other, so one has to run backwards for both
        // doors to swing the same way. If they move in opposite directions
        // when you test, move REVERSE to the other servo.
        holderLeft.setDirection(Servo.Direction.REVERSE);
        holderRight.setDirection(Servo.Direction.FORWARD);
//        holderLeft.setDirection(Servo.Direction.FORWARD); // started here / reversed for tuning
//        holderRight.setDirection(Servo.Direction.REVERSE);

        // Start closed. Servos move as soon as they get a position,
        // so keep hands clear when pressing INIT.
        setDoors(CLOSED_POS);

        telemetry.addLine("Ready. Left bumper toggles the doors.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean leftBumper = gamepad1.left_bumper;

            // Toggle only on the moment the bumper goes down, not while held.
            if (leftBumper && !lastLeftBumper) {
                doorOpen = !doorOpen;
                setDoors(doorOpen ? OPEN_POS : CLOSED_POS);
            }
            lastLeftBumper = leftBumper;

            telemetry.addData("Doors", doorOpen ? "OPEN" : "CLOSED");
            telemetry.addData("Left pos", holderLeft.getPosition());
            telemetry.addData("Right pos", holderRight.getPosition());
            telemetry.update();
        }
    }

    private void setDoors(double position) {
        holderLeft.setPosition(position);
        holderRight.setPosition(position);
    }
}

/*
 * TUNING NOTES
 * 1. In the robot configuration, set both ports as "Servo" (not Continuous
 *    Rotation), named exactly shooter_holder_left and shooter_holder_right.
 * 2. Before attaching the horns, run this OpMode so the servos sit at
 *    CLOSED_POS, then attach each horn with its door in the closed spot.
 *    This keeps the two sides lined up.
 * 3. Adjust OPEN_POS in small steps until the doors open as far as you want.
 *    goBILDA servos cover about 270-300 degrees across 0.0-1.0, so a small
 *    change is a big swing.
 * 4. If a door strains or buzzes at either end, back that value off a little
 *    so the servo isn't pushing against the door's hard stop.
 */
