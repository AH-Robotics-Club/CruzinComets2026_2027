package org.firstinspires.ftc.teamcode.mechanisms;


import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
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


        /*
        *
        * Servos are essentially small motors with two modes: servo mode and continuous rotation mode.
        * As of 12/3/2026 we are using Dual Mode Gobilda Servos.
        * In Servo Mode, they can turn up to 300 degrees accurately.
        * In Continuous Rotation Mode, they can be powered between [-1.0, 1.0] for backwards and forwards.
        *
        * The servos we use are much weaker than motors, so we use them for weak tasks
        *
        * */

        // The left and right servos are on the sides of the intake to funnel the balls in
        // The transition servo hits the ball in towards the shooter
        left_servo = hwMap.get(CRServo.class, "left_servo");
        right_servo = hwMap.get(CRServo.class, "right_servo");
        transition = hwMap.get(CRServo.class, "transition");

        // The left and right servos need to be opposite to funnel balls in
        right_servo.setDirection(DcMotorSimple.Direction.REVERSE);

        // The transition servo was installed reversed, so we need to reverse it.
        transition.setDirection(DcMotorSimple.Direction.REVERSE);

        // Here we define the intake motor to be of type DC (Direct Current) Motor Extended class with some deviceName.
        // It is extended so we can control the motor with velocity and encoders.
        intake_motor = hwMap.get(DcMotorEx.class, deviceName);
        // This sets the encoder count to 0.
        intake_motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        // Now the motor will run based on the encoder now
        intake_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        /*
        * How encoders work.
        * When a motor turns, the motor counts how much it has turned. It counts in terms of ticks.
        * The Gobilda motors we use count 28 ticks per full rotation.
        * By using the encoder and the clock on the robot, we can make the motor turn at some exact velocity (ticks/second)
        *
        * If we do not use encoders, the natural variation in the voltage source
        *       and factory defects will cause the motors to run at an unwanted speed.
        *
        * */


        telemetry = telemetry;
        gamepad1 = gamepad;

    }

    public static void on() {

        // If the right bumper on the gamepad is pressed down,
        // the intake motor and servos will be turned ON or OFF
        if (gamepad1.rightBumperWasPressed()) {
            // ! (Exclamation mark) is the same as not
            intakeRunning = !intakeRunning;

            // If we set the intake to run, we turn on the intake motor to 5000 ticks per second
            // Then we turn on the left and right servo to full power
            // Otherwise we turn off everything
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

        // If the left bumper is pressed, we toggle the transition ON or OFF
        if (gamepad1.leftBumperWasPressed()) {
            // Transition power is inverted
            // If it was false, it is true
            // If it was true, it is false
            transitionPower = !transitionPower;

            // If we want to run the transition, turn it on to full power
            // Else, turn it off
            if (transitionPower) {
                transition.setPower(1.0);
            } else {
                transition.setPower(0);
            }

        }


    }


}