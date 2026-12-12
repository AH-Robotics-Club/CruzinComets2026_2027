package org.firstinspires.ftc.teamcode.mechanisms;

import static java.lang.Math.max;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;


// TODO Add PD loop for strafing in front of the AprilTag

public class AutoAlign {

    // ----------- Return Variables -----------
    private static double rotate;
    private static double forward;
    private static double strafe;

    // ----------- Rotation PID Controller -----------
    private static double kP = 0.0420; // Experimentally determined P value
    private static double error = 0.0;
    private static double lastError = 0.0;
    private static double goalX = 0.0; // Offset
    private static double goalY = 0.0; // Offset
    private static double angle_tolerance = 0.4;
    private static double kD = 0.0001; // Experimentally determined D value
    private static double curTime = 0;
    private static double lastTime = 0;

    // ----------- Forward PID Controller -----------
    private static double kP_distance = 0.0400; // Experimentally determined P value
    private static double error_distance = 0.0;
    private static double lastError_distance = 0.0;
    private static double goalRange = 60; // Offset
    private static double distance_tolerance = 0.4;
    private static double kD_distance = 0.0005; // Experimentally determined D value
    private static double curTime_distance = 0;
    private static double lastTime_distance = 0;

    // ----------- Forward PID Controller -----------
    private static double kP_strafe = 0.1; // Experimentally determined P value
    private static double error_strafe = 0.0;
    private static double lastError_strafe = 0.0;
    private static double goal_strafe_x = 0.0; // Offset
    private static double strafe_tolerance = 0.01;
    private static double kD_strafe = 0.0001; // Experimentally determined D value
    private static double curTime_strafe = 0;
    private static double lastTime_strafe = 0;

    static ElapsedTime timer;

    public static void init() {
        timer = new ElapsedTime();
    }

    public static double rotate(AprilTagClusterDetection tag) {
        error = goalX - tag.ftcPose.bearing;

        if (Math.abs(error) < angle_tolerance) {
            rotate = 0;

        } else {
            double pTerm = error * kP;

            curTime = timer.time();
            double dT = curTime - lastTime;
            double dTerm = ((error - lastError) / dT) * kD;

            rotate = Range.clip(pTerm + dTerm, -1, 1);

            lastError = error;
            lastTime = curTime;
        }
        return rotate;
    }

    public static double forward(AprilTagClusterDetection tag) {

        error_distance = -(goalRange - tag.ftcPose.range * Math.cos(tag.ftcPose.elevation * Math.PI / 180.0));

        if (Math.abs(error_distance) < distance_tolerance) {
            forward = 0;
        } else {
            double pTerm_distance = error_distance * kP_distance;

            curTime_distance = timer.time();
            double dT_distance = curTime_distance - lastTime_distance;
            double dTerm_distance = ((error_distance - lastError_distance) / dT_distance) * kD_distance;

            forward = Range.clip(pTerm_distance + dTerm_distance, -0.4, 0.4);

            lastError_distance = error_distance;
            lastTime_distance = curTime_distance;
        }
        return forward;
    }



    public static double[] test_forward_strafe_rotate(AprilTagClusterDetection tag) {

        // Target pose relative to the camera (in inches and degrees)
        // Set TARGET_X to your camera's horizontal offset from robot/mechanism center
        final double TARGET_X = 0.0;
        final double TARGET_Y = 70.0;
        final double TARGET_YAW = 0.0;

        // Proportional (P) gains - tune carefully on your robot
        final double KP_STRAFE = 0.035; // power per inch of x error
        final double KP_DRIVE = 0.030; // power per inch of y error
        final double KP_TURN = 0.015; // power per degree of yaw error

        // Minimum power to overcome static friction once outside tolerance
        final double MIN_DRIVE_POWER = 0.12;
        final double MIN_TURN_POWER = 0.10;

        // Stop tolerances (deadband)
        final double X_TOLERANCE_IN = 2.0;
        final double Y_TOLERANCE_IN = 2.00;
        final double YAW_TOLERANCE_DEG = 2.0;

        double test_drive = 0.0;
        double test_strafe = 0.0;
        double test_rotate = 0.0;

        if (tag != null && tag.ftcPose != null) {
            double xError = tag.ftcPose.x - TARGET_X;
            double yError = tag.ftcPose.y - TARGET_Y;
            double yawError = tag.ftcPose.yaw - TARGET_YAW;

            boolean xAligned = Math.abs(xError) <= X_TOLERANCE_IN;
            boolean yAligned = Math.abs(yError) <= Y_TOLERANCE_IN;
            boolean yawAligned = Math.abs(yawError) <= YAW_TOLERANCE_DEG;

            if (xAligned && yAligned && yawAligned) {
                test_strafe = 0.0;
                test_drive = 0.0;
                test_rotate = 0.0;
            } else {
                test_strafe = xAligned ? 0.0 : max(xError * KP_STRAFE, MIN_DRIVE_POWER);
                test_drive = yAligned ? 0.0 : max(yError * KP_DRIVE, MIN_DRIVE_POWER);
                // Negative sign depends on your motor turn convention; flip if turning the wrong way
                test_rotate = yawAligned ? 0.0 : max(-yawError * KP_TURN, MIN_TURN_POWER);

            }

        }

        return new double[]{test_drive, test_strafe, test_rotate};
    }


    // DO NOT USE BROKEN
    public static double strafe(AprilTagClusterDetection tag){
        error_strafe = (goal_strafe_x  - tag.ftcPose.x);

        if (Math.abs(error_strafe)<strafe_tolerance){
            strafe = 0;
        }else{
            double pTerm_distance = error_strafe * kP_strafe;

            curTime_strafe = timer.time();
            double dT_distance = curTime_strafe - lastTime_strafe;
            double dTerm_distance = ((error_strafe-lastError_distance) / dT_distance)*kD_strafe;

            strafe = Range.clip(pTerm_distance+dTerm_distance, -0.4, 0.4);

            lastError_distance = error_distance;
            lastTime_strafe=curTime_strafe;
        }
        return strafe;
    }

}
