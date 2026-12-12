package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.mechanisms.Constants.dpad_speed;
import static org.firstinspires.ftc.teamcode.mechanisms.Constants.drive_speed;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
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
        Camera.init("camera", hardwareMap, telemetry, true);
        telemetry.update();
    }

    @Override
    public void loop() {
        telemetry.addData("Auto Align: ", autoAlign);

        forward = -gamepad1.left_stick_y * drive_speed + dpad_speed * ((gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0));
        strafe = -gamepad1.left_stick_x * drive_speed - dpad_speed * ((gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0));
        rotate = gamepad1.right_stick_x * drive_speed;

        if (gamepad1.crossWasReleased()) {
            autoAlign = !autoAlign;

        }


        if (autoAlign) {
            Camera.scoringTag("blue").ifPresent((tag) -> {
                forward = AutoAlign.forward(tag);
                rotate = AutoAlign.rotate(tag);
                telemetry.addData("matrix", tag.rawPose.R);

                VectorF normal = tag.rawPose.R.getColumn(2);
                VectorF range = new VectorF((float) tag.ftcPose.x, (float) tag.ftcPose.y, 0);
                double dot = normal.dotProduct(range);
                double normal_magnitude = normal.magnitude();
                double range_magnitude = range.magnitude();


                double angle = Math.acos(dot/(normal_magnitude*range_magnitude));

                telemetry.addData("X", tag.ftcPose.x);
                telemetry.addData("Y", tag.ftcPose.y);
                telemetry.addData("Z", tag.ftcPose.y);
                telemetry.addData("Roll", tag.ftcPose.roll);
                telemetry.addData("Pitch", tag.ftcPose.pitch);
                telemetry.addData("Yaw", tag.ftcPose.yaw);
                telemetry.addLine();
                telemetry.addData("Angle", angle);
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

        telemetry.update();


    }
}