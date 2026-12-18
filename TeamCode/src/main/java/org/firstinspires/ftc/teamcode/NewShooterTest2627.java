package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp(name = "NewShooterTest2627", group = "Test")
public class NewShooterTest2627 extends OpMode {


    DcMotorEx shooter_front, shooter_back;



    private boolean prevUpArrow = false;
    private boolean prevDownArrow = false;


    boolean prevX = false;
    boolean prevB = false;
    boolean shooterOn = false;

    double shooter_front_start = 1000;

    double shooter_back_start = 1000;


    @Override
    public void init() {

        shooter_front = hardwareMap.get(DcMotorEx.class, "shooter_front");
        shooter_back = hardwareMap.get(DcMotorEx.class, "shooter_back");




        // Motor directions
        shooter_front.setDirection(DcMotor.Direction.FORWARD); // changed from reverse to forward 12-16 7.30pm(it should be forward when shooter facing down, and reverse when shooter facing up)
        shooter_back.setDirection(DcMotor.Direction.FORWARD); // same

        // Brake on zero power — hard stop when sticks are released
        shooter_front.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter_back.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Encoder-regulated velocity (RUN_USING_ENCODER uses the PID controller
        // built into the motor driver hub so all four wheels hold their set speed
        // independently — this also helps compensate for the FR motor variance)

        shooter_front.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_back.setMode(DcMotor.RunMode.RUN_USING_ENCODER);



        // IMU — built into the REV Control Hub.
        // Adjust logoFacingDirection / usbFacingDirection to match how your
        // Control Hub is physically mounted on the robot.


        telemetry.addData("Status", "Initialized — waiting for start");
        telemetry.update();
    }

    public void start() {

        shooter_front.setVelocity(shooter_front_start);
        shooter_back.setVelocity(shooter_back_start);

    }

    @Override
    public void loop() {


        boolean xPressed = gamepad1.x;
        boolean bPressed = gamepad1.b;


        boolean up_arrow = gamepad1.dpad_up;
        boolean down_arrow = gamepad1.dpad_down;
        double shooter_front_velocity = shooter_front.getVelocity();
        double shooter_back_velocity = shooter_back.getVelocity();


        // Right arrow: move up by 100 per press
        if (up_arrow && xPressed) {
            shooter_front.setVelocity(shooter_front_velocity);
            shooter_front_velocity += 100;
            shooter_front.setVelocity(shooter_front_velocity);
        }
        // Left arrow: move down by 100 per press
        if (down_arrow && xPressed) {
            shooter_front.setVelocity(shooter_front_velocity);
            shooter_front_velocity -= 100;
            shooter_front.setVelocity(shooter_front_velocity);
        }

        prevUpArrow = up_arrow;
        prevDownArrow = down_arrow;



        // Right arrow: move up by 100 per press
        if (up_arrow && bPressed) {
            shooter_back.setVelocity(shooter_back_velocity);
            shooter_back_velocity += 100;
            shooter_back.setVelocity(shooter_back_velocity);
        }
        // Left arrow: move down by 100 per press
        if (down_arrow && bPressed) {
            shooter_back.setVelocity(shooter_back_velocity);
            shooter_back_velocity -= 100;
            shooter_back.setVelocity(shooter_back_velocity);
        }

        prevUpArrow = up_arrow;
        prevDownArrow = down_arrow;




        telemetry.addData("Shooter_front_velocity", shooter_front_velocity);
        telemetry.addData("Shooter_back_velocity", shooter_back_velocity);
        telemetry.update();
    }


}

