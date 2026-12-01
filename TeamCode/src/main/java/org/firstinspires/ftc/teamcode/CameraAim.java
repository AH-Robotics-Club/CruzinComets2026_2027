package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.mechanisms.Camera;
import org.firstinspires.ftc.teamcode.mechanisms.Constants;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

@TeleOp
public class CameraAim extends OpMode {

    private Follower robot;


    private DcMotorEx shooter;



    // ----------- PID Controller -----------
    double kP = 0.002;
    double error = 0.0;
    double lastError = 0.0;
    double goalX = 0.0; // Offset
    double goalY = 0.0; // Offset
    double angle_tolerance = 0.4;
    double kD = 0.0001;
    double curTime = 0;
    double lastTime = 0;

    // ---------------------- driving setup ----------------------
    double forward, strafe, rotate;

    // ---------------------- controller based PD tuning ----------------------
    double[] stepSizes = {0.1, 0.01, 0.001, 0.0001};
    int stepIndex = 2;

    // -------------------------- Apriltag ------------------------------
    AprilTagClusterDetection b_aud;


    @Override
    public void init() {
        Camera.init("camera", hardwareMap, telemetry, false);

        robot = Constants.create(hardwareMap);

        robot.setPose(new Pose(0, 0, 0));
        Intake.init(hardwareMap, gamepad1, telemetry, "intake");
        Shooter.init(hardwareMap, gamepad1, telemetry, "shooter");
        telemetry.addLine("Initialized");
    }

    public void start(){
        resetRuntime();
        curTime=getRuntime();
    }

    @Override
    public void loop() {
        ;
        // Get mecanum drive inputs
        forward = -gamepad1.left_stick_y;
        strafe = -gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;

        // P = 0.0420
        // D = 0.0001
        kP=0.0420;
        kD = 0.0001;

        // Get apriltag info
        Camera.get("BLUE AUDIENCE").ifPresent((tag)->{
            telemetry.addLine("Detected April Tag");
            telemetry.addData("April Tag Range", tag.ftcPose.range*Math.cos(tag.ftcPose.elevation*Math.PI/180.0));


            // ----------------------------- Auto Align Rotation Logic -----------------------------

            if (gamepad1.left_trigger_pressed){
                telemetry.addLine("Left Trigger in loop");

                error = goalX  - tag.ftcPose.bearing;

                if (Math.abs(error)<angle_tolerance){
                    rotate = 0;
                }else{
                    double pTerm = error * kP;

                    curTime = getRuntime();
                    double dT = curTime - lastTime;
                    double dTerm = ((error-lastError) / dT)*kD;

                    rotate = Range.clip(pTerm+dTerm, -1, 1);

                    lastError = error;
                    lastTime=curTime;
                }
            }
            else{
                lastTime=getRuntime();
                lastError=0;

            }
        });



        // Drive our motors!!!

        robot.manual(
                forward,
                strafe,
                -rotate
        );


        // Update P and D on the fly
        // 'B' button cycles through different step sizes for tuning precision
//        if (gamepad1.bWasPressed()){
//            stepIndex = (stepIndex+1)%stepSizes.length; // Modulo wraps the index back to 0.
//        }
//
//        if (gamepad1.dpadLeftWasPressed()){
//            kP-=stepSizes[stepIndex];
//        }
//        if (gamepad1.dpadRightWasPressed()){
//            kP+=stepSizes[stepIndex];
//        }
//
//        if (gamepad1.dpadUpWasPressed()){
//            kD+=stepSizes[stepIndex];
//        }
//        if (gamepad1.dpadDownWasPressed()){
//            kD-=stepSizes[stepIndex];
//        }



        telemetry.addData("Rotate", rotate);
        telemetry.addData("Left Trigger", gamepad1.left_trigger_pressed);


//        telemetry.addLine("---------------------------------");
//        telemetry.addData("Tuning P", "%.4f (D-Pad L/R)", kP);
//        telemetry.addData("Tuning D", "%.4f (D-Pad U/D)", kD);
//        telemetry.addData("Step Size", "%.4f (O)", stepSizes[stepIndex]);


        Intake.on();
        robot.update();
        telemetry.update();
        Shooter.on();



    }
}


