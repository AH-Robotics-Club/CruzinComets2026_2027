package org.firstinspires.ftc.teamcode.mechanisms;


import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class Shooter {

    private static DcMotorEx shooter;

    private static double rps = 0;
    private final static double ticks_per_rotation = 28;

    private static int direction = 1;

    private static Gamepad gamepad1;
    private static Telemetry telemetry;

    public static void init(HardwareMap hwMap, Gamepad gamepad, Telemetry telemetry, String deviceName) {
        telemetry=telemetry;
        gamepad1 = gamepad;

        shooter = hwMap.get(DcMotorEx.class, deviceName);

        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


    }

    public static void on() {

        if (gamepad1.dpadUpWasReleased()){
            rps += 5*direction;
        }else if (gamepad1.dpadDownWasReleased()){
            rps -= 5*direction;
        }else if (gamepad1.xWasReleased()){
            direction*=-1;
            rps*=-1;
        }


        telemetry.addData("Motor Velocity", shooter.getVelocity());
        telemetry.addData("RPS", rps);
        telemetry.addData("Target Velocity", rps*ticks_per_rotation);

        telemetry.update();


        shooter.setVelocity(rps*ticks_per_rotation);
    }
}