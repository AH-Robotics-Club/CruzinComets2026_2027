package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Constants;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;

@TeleOp(name = "Shooter Test")
public class ShooterTest extends OpMode {
    private DcMotorEx shooter;

    private double rps = 0;
    private final double ticks_per_rotation = 28;
    private double target_speed;
    private double current_velocity;

    private int direction = 1;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


    }

    @Override
    public void loop() {

        if (gamepad1.dpadUpWasReleased()){
            rps += 5*direction;
        }else if (gamepad1.dpadDownWasReleased()){
            rps -= 5*direction;
        }else if (gamepad1.xWasReleased()){
            direction*=-1;
            rps*=-1;
        }

        target_speed = rps*ticks_per_rotation;
        current_velocity = shooter.getVelocity();

        telemetry.addData("Motor Velocity:", current_velocity);
        telemetry.addData("RPS:", rps);
        telemetry.addData("Target Velocity:", target_speed);
        telemetry.addLine();
        telemetry.addData("Error (%):", 100*(target_speed-current_velocity)/target_speed);

        telemetry.update();


        shooter.setVelocity(rps*ticks_per_rotation);


    }
}