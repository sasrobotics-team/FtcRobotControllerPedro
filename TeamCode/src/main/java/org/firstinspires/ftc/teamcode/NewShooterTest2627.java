package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp(name = "NewShooterTest2627", group = "Test")
public class NewShooterTest2627 extends OpMode {


    DcMotorEx shooter_front_left, shooter_front_right, shooter_back;



    private boolean prevUpArrow = false;
    private boolean prevDownArrow = false;


    boolean prevX = false;
    boolean prevB = false;
    boolean prevY = false;
    boolean shooterOn = false;

    double shooter_velo_start = 6000;


    @Override
    public void init() {

        shooter_front_left = hardwareMap.get(DcMotorEx.class, "shooter_front_left");
        shooter_front_right = hardwareMap.get(DcMotorEx.class, "shooter_front_right");
        shooter_back = hardwareMap.get(DcMotorEx.class, "shooter_back");




        // Motor directions
        shooter_front_left.setDirection(DcMotor.Direction.REVERSE); // changed from reverse to forward 12-16 7.30pm(it should be forward when shooter facing down, and reverse when shooter facing up)
        shooter_front_right.setDirection(DcMotor.Direction.REVERSE); // same
        shooter_back.setDirection(DcMotor.Direction.REVERSE); // same

        // Brake on zero power — hard stop when sticks are released
        shooter_front_left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter_front_right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter_back.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Encoder-regulated velocity (RUN_USING_ENCODER uses the PID controller
        // built into the motor driver hub so all four wheels hold their set speed
        // independently — this also helps compensate for the FR motor variance)

        shooter_front_left.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_front_right.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_back.setMode(DcMotor.RunMode.RUN_USING_ENCODER);



        // IMU — built into the REV Control Hub.
        // Adjust logoFacingDirection / usbFacingDirection to match how your
        // Control Hub is physically mounted on the robot.


        telemetry.addData("Status", "Initialized — waiting for start");
        telemetry.update();
    }

    public void start() {

        shooter_front_left.setVelocity(shooter_velo_start);
        shooter_front_right.setVelocity(shooter_velo_start);
        shooter_back.setVelocity(shooter_velo_start);

    }

    @Override
    public void loop() {



        boolean yPressed = gamepad1.y;
        boolean xPressed = gamepad1.x;
        boolean bPressed = gamepad1.b;


        boolean up_arrow = gamepad1.dpad_up;
        boolean down_arrow = gamepad1.dpad_down;
        double shooter_front_left_velocity = shooter_front_left.getVelocity();
        double shooter_front_right_velocity = shooter_front_left.getVelocity();
        double shooter_back_velocity = shooter_front_left.getVelocity();


        // Right arrow: move up by 100 per press
        if (up_arrow && xPressed) {
            shooter_front_left.setVelocity(shooter_front_left_velocity);
            shooter_front_left_velocity += 100;
            shooter_front_left.setVelocity(shooter_front_left_velocity);
        }
        // Left arrow: move down by 100 per press
        if (up_arrow && xPressed) {
            shooter_front_left.setVelocity(shooter_front_left_velocity);
            shooter_front_left_velocity -= 100;
            shooter_front_left.setVelocity(shooter_front_left_velocity);
        }

        prevUpArrow = up_arrow;
        prevDownArrow = down_arrow;


        // Right arrow: move up by 100 per press
        if (up_arrow && yPressed) {
            shooter_front_right.setVelocity(shooter_front_right_velocity);
            shooter_front_right_velocity += 100;
            shooter_front_right.setVelocity(shooter_front_right_velocity);
        }
        // Left arrow: move down by 100 per press
        if (up_arrow && yPressed) {
            shooter_front_right.setVelocity(shooter_front_right_velocity);
            shooter_front_right_velocity -= 6000;
            shooter_front_right.setVelocity(shooter_front_right_velocity);
        }

        prevUpArrow = up_arrow;
        prevDownArrow = down_arrow;

        // Right arrow: move up by 100 per press
        if (up_arrow && bPressed) {
            shooter_back.setVelocity(shooter_back_velocity);
            shooter_back_velocity += 6000;
            shooter_back.setVelocity(shooter_back_velocity);
        }
        // Left arrow: move down by 100 per press
        if (up_arrow && bPressed) {
            shooter_back.setVelocity(shooter_back_velocity);
            shooter_back_velocity -= 6000;
            shooter_back.setVelocity(shooter_back_velocity);
        }

        prevUpArrow = up_arrow;
        prevDownArrow = down_arrow;




        telemetry.addData("Shooter_front_left_velocity", shooter_front_left_velocity);
        telemetry.addData("Shooter_front_right_velocity", shooter_front_right_velocity);
        telemetry.addData("Shooter_back_velocity", shooter_back_velocity);
        telemetry.update();
    }


}

