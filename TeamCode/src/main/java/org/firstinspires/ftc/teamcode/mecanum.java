package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.AutoAlign;
import org.firstinspires.ftc.teamcode.mechanisms.Camera;
import org.firstinspires.ftc.teamcode.mechanisms.Constants;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;


@TeleOp(name = "Mecanum")
public class mecanum extends OpMode {
    private static ElapsedTime timer = new ElapsedTime();
    private double startTime;

    private Follower follower;

    boolean motorRunning = false;


    // Motor Inputs
    private double forward;
    private double strafe;
    private double rotate;

    boolean autoAlign;


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        follower.setPose(new Pose(0, 0, 0));
        Intake.init(hardwareMap, gamepad1, telemetry, "intake");
        Shooter.init(hardwareMap, gamepad1, telemetry, "shooter");
        AutoAlign.init();
        startTime = timer.seconds();

        // Remember to initialize camera
        Camera.init("camera", hardwareMap, telemetry, false);

    }

    @Override
    public void loop() {
        telemetry.addData("Pose X:", follower.pose().x());
        telemetry.addData("Pose Y:", follower.pose().y());
        telemetry.addData("Heading:", follower.pose().heading());
        telemetry.update();

        forward = -gamepad1.left_stick_y + ((gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0));
        strafe = -gamepad1.left_stick_x - ((gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0));
        rotate = gamepad1.right_stick_x;

        if (gamepad1.right_trigger_pressed) {
            autoAlign = !autoAlign;

        }
        if (autoAlign) {
            Camera.get("BLUE AUDIENCE").ifPresent((tag) -> {
                rotate = AutoAlign.rotate(tag);
                forward = AutoAlign.forward(tag);
            });
        }

        follower.manual(
                forward,
                strafe,
                -rotate
        );

        Intake.on();
        follower.update();

        Shooter.on();



    }
}