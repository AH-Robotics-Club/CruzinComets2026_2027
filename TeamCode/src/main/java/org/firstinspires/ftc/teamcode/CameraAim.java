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



    // ----------- Rotation PID Controller -----------
    double kP=0.0420; // Experimentally determined P value
    double error = 0.0;
    double lastError = 0.0;
    double goalX = 0.0; // Offset
    double goalY = 0.0; // Offset
    double angle_tolerance = 0.4;
    double kD = 0.0001; // Experimentally determined D value
    double curTime = 0;
    double lastTime = 0;

    // ----------- Forward PID Controller -----------
    double kP_distance=0.0500; // Experimentally determined P value
    double error_distance = 0.0;
    double lastError_distance = 0.0;
    double goalRange = 50.0; // Offset
    double goalY_distance = 0.0; // Offset
    double distance_tolerance = 0.4;
    double kD_distance = 0.0010; // Experimentally determined D value
    double curTime_distance = 0;
    double lastTime_distance = 0;

    // ---------------------- driving setup ----------------------
    double forward, strafe, rotate;

    // ---------------------- controller based PD tuning ----------------------
    double[] stepSizes = {0.1, 0.01, 0.001, 0.0001};
    int stepIndex = 2;

    // -------------------------- Apriltag ------------------------------
    AprilTagClusterDetection b_aud; //set to blue audience as of now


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


            if (gamepad1.right_trigger_pressed){
                telemetry.addLine("Right Trigger in loop");

                error_distance = -(goalRange  - tag.ftcPose.range*Math.cos(tag.ftcPose.elevation*Math.PI/180.0));

                if (Math.abs(error_distance)<distance_tolerance){
                    forward = 0;
                }else{
                    double pTerm_distance = error_distance * kP_distance;

                    curTime_distance = getRuntime();
                    double dT_distance = curTime_distance - lastTime_distance;
                    double dTerm_distance = ((error_distance-lastError_distance) / dT_distance)*kD_distance;

                    forward = Range.clip(pTerm_distance+dTerm_distance, -1, 1);

                    lastError_distance = error_distance;
                    lastTime_distance=curTime_distance;
                }
            }
            else{
                lastTime_distance=getRuntime();
                lastError_distance=0;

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
//            kP_distance-=stepSizes[stepIndex];
//        }
//        if (gamepad1.dpadRightWasPressed()){
//            kP_distance+=stepSizes[stepIndex];
//        }
//
//        if (gamepad1.dpadUpWasPressed()){
//            kD_distance+=stepSizes[stepIndex];
//        }
//        if (gamepad1.dpadDownWasPressed()){
//            kD_distance-=stepSizes[stepIndex];
//        }



        telemetry.addData("Rotate", rotate);
        telemetry.addData("Left Trigger", gamepad1.left_trigger_pressed);


//        telemetry.addLine("---------------------------------");
//        telemetry.addData("Tuning P", "%.4f (D-Pad L/R)", kP_distance);
//        telemetry.addData("Tuning D", "%.4f (D-Pad U/D)", kD_distance);
//        telemetry.addData("Step Size", "%.4f (O)", stepSizes[stepIndex]);


        Intake.on();
        robot.update();
        telemetry.update();
        Shooter.on();



    }
}


