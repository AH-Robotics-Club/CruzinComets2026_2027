package org.firstinspires.ftc.teamcode.mechanisms;


import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class Intake {

    static boolean intakeRunning = false;
    private static DcMotorEx intake_motor;
    private static Gamepad gamepad1;
    private static Telemetry telemetry;
    private static CRServo left_servo;
    private static CRServo right_servo;
    private static CRServo transition;

    private static boolean transitionPower;


    public static void init(HardwareMap hwMap, Gamepad gamepad, Telemetry telemetry, String deviceName) {



        left_servo = hwMap.get(CRServo.class, "left_servo");
        right_servo = hwMap.get(CRServo.class, "right_servo");
        transition = hwMap.get(CRServo.class, "transition");


        intake_motor = hwMap.get(DcMotorEx.class, deviceName);
        intake_motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        intake_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        telemetry = telemetry;
        gamepad1 = gamepad;

    }

    public static void on() {

        if (gamepad1.rightBumperWasPressed()) {
            intakeRunning = !intakeRunning;

            if (intakeRunning) {
                intake_motor.setVelocity(5000);
                left_servo.setPower(1.0);
                right_servo.setPower(1.0);
            } else {
                intake_motor.setVelocity(0);
                left_servo.setPower(0);
                right_servo.setPower(0);
            }
        }
        if (gamepad1.leftBumperWasPressed()) {
            transitionPower = !transitionPower;
            if (transitionPower) {
                transition.setPower(1.0);
            } else {
                transition.setPower(0);
            }

        }


    }


}