package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Constants;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

@TeleOp(name = "Mecanum")
public class mecanum extends OpMode {
    private static ElapsedTime timer = new ElapsedTime();
    private double startTime;

    private Follower follower;

    boolean motorRunning = false;

    private DcMotorEx shooter;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        follower = Constants.create(hardwareMap);

        follower.setPose(new Pose(0, 0, 0));
        Intake.init(hardwareMap, gamepad1, telemetry, "intake");
        Shooter.init(hardwareMap, gamepad1, telemetry, "shooter");
        startTime = timer.seconds();
    }

    @Override
    public void loop() {
        telemetry.addData("Pose X:", follower.pose().x());
        telemetry.addData("Pose Y:", follower.pose().y());
        telemetry.addData("Heading:", follower.pose().heading());
        telemetry.update();




        follower.manual(
                -gamepad1.left_stick_y+((gamepad1.dpad_up?1:0)-(gamepad1.dpad_down?1:0)),
                -gamepad1.left_stick_x-((gamepad1.dpad_right?1:0)-(gamepad1.dpad_left?1:0)),
                gamepad1.right_stick_x
        );

        Intake.on();
        follower.update();
//
//        shooter.setPower(gamepad1.right_bumper?1.0:0);


    }
}