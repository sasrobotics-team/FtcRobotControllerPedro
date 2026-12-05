package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "LeaveParkAuto", group = "Autonomous")
public class LeaveParkAuto extends LinearOpMode {

    DcMotorEx shooter, intake;
    Servo shooter_gate, shooter_hood, hand, intake_holder_right, intake_holder_left;
    double shooter_hood_start = 0.33;
    double intake_holder_closed = 0.87; // 0.13;
    double intake_holder_open = 0.91;

    double START_POS = 0.45;
    double MOVED_POS = 0.62;   // about 45° from start
    double shooter_hood_position = 0.8;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(12.285, 103.3475, 180);
    private final Pose path1Control1 = poseFactory.of(16.4902, 31.9183, 0);

    // Autonomous routine
    public Command autoRoutine() {
        shooter_hood.setPosition(shooter_hood_position);
        shooter_gate.setPosition(MOVED_POS);
        shooter.setVelocity(-1400);
        sleep(5000);
        intake_holder_right.setPosition(intake_holder_open);
        intake_holder_left.setPosition(intake_holder_open);
        intake.setVelocity(-2000);
        sleep(2000);
        return sequential(
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        shooter_gate = hardwareMap.get(Servo.class, "shooter_gate");
        shooter_hood = hardwareMap.get(Servo.class, "shooter_hood");
        intake_holder_right = hardwareMap.get(Servo.class, "intake_holder_right");
        intake_holder_left = hardwareMap.get(Servo.class, "intake_holder_left");
        hand = hardwareMap.get(Servo.class, "hand");
        intake_holder_left.setDirection(Servo.Direction.REVERSE); // changed these
        intake_holder_right.setDirection(Servo.Direction.FORWARD);
        intake_holder_right.setPosition(intake_holder_closed);
        intake_holder_left.setPosition(intake_holder_closed);
        hand.setPosition(0.5);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter_gate.setPosition(START_POS);
        shooter_hood.setPosition(shooter_hood_start);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}
