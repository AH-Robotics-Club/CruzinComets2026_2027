package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

public class AutoAlign {

    // ----------- Return Variables -----------
    private static double rotate;
    private static double forward;

    // ----------- Rotation PID Controller -----------
    private static double kP=0.0420; // Experimentally determined P value
    private static double error = 0.0;
    private static double lastError = 0.0;
    private static double goalX = 0.0; // Offset
    private static double goalY = 0.0; // Offset
    private static double angle_tolerance = 0.4;
    private static double kD = 0.0001; // Experimentally determined D value
    private static double curTime = 0;
    private static double lastTime = 0;

    // ----------- Forward PID Controller -----------
    private static double kP_distance=0.0400; // Experimentally determined P value
    private static double error_distance = 0.0;
    private static double lastError_distance = 0.0;
    private static double goalRange = 50.0; // Offset
    private static double goalY_distance = 0.0; // Offset
    private static double distance_tolerance = 0.4;
    private static double kD_distance = 0.0001; // Experimentally determined D value
    private static double curTime_distance = 0;
    private static double lastTime_distance = 0;

    static ElapsedTime timer;

    public static void init(){
        timer = new ElapsedTime();
    }

    public static double rotate(AprilTagClusterDetection tag){
        error = goalX  - tag.ftcPose.bearing;

        if (Math.abs(error)<angle_tolerance){
            rotate = 0;

        }else{
            double pTerm = error * kP;

            curTime = timer.time();
            double dT = curTime - lastTime;
            double dTerm = ((error-lastError) / dT)*kD;

            rotate = Range.clip(pTerm+dTerm, -1, 1);

            lastError = error;
            lastTime=curTime;
        }
        return rotate;
    }

    public static double forward(AprilTagClusterDetection tag){

        error_distance = -(goalRange  - tag.ftcPose.range*Math.cos(tag.ftcPose.elevation*Math.PI/180.0));

        if (Math.abs(error_distance)<distance_tolerance){
            forward = 0;
        }else{
            double pTerm_distance = error_distance * kP_distance;

            curTime_distance = timer.time();
            double dT_distance = curTime_distance - lastTime_distance;
            double dTerm_distance = ((error_distance-lastError_distance) / dT_distance)*kD_distance;

            forward = Range.clip(pTerm_distance+dTerm_distance, -0.4, 0.4);

            lastError_distance = error_distance;
            lastTime_distance=curTime_distance;
        }
        return forward;
    }

}
