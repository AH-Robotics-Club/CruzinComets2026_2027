package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;



/*
This mechanism will be used for detecting April Tag clusters

April Tag clusters are several April Tags next to each other in a specific location.
Look at the Hive for an example.

There are no single April Tags this year, but incomplete detections may lead to single detections.

Detecting a cluster allows for accurate localization.


 */


public class Camera {

    private static AprilTagProcessor aprilTag;
    private static VisionPortal visionPortal;

    private static boolean telemetryOn; // Only turn on telemetry is we want to
    private static Telemetry telemetry;

    public static void init(String cameraName, HardwareMap hardwareMap, Telemetry external_telemetry, boolean useTelemetry) {
        telemetry = external_telemetry;
        telemetryOn = useTelemetry;
        if (telemetryOn) {
            telemetry.addLine("Camera initialized");
        }
        aprilTag = new AprilTagProcessor.Builder()

                // The following default settings are available to un-comment and edit as needed.
                .setDrawAxes(true) // Changed in V12.0
                .setDrawTagOutline(true)
                //.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                //.setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                //.setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawCubeProjection(true)

                // == CAMERA CALIBRATION ==
                // If you do not manually specify calibration parameters, the SDK will attempt
                // to load a predefined calibration for your camera.
                //.setLensIntrinsics(578.272, 578.272, 402.145, 221.506)
                // ... these parameters are fx, fy, cx, cy.

                .build();
// Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();


        builder.setCamera(hardwareMap.get(WebcamName.class, cameraName));


        // Set and enable the processor.
        builder.addProcessor(aprilTag);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();


    }

    // Return the names of all detected tags in a list
    public static List<String> detectedTags() {
        if (telemetryOn) {
            telemetry.addLine("Detecting");

        }

        // We will put the integer numbers of the detected tags here
        // We don't need all of the information for every tag
        List<String> detected_tags = new ArrayList<String>();

        // Get a list of detected tags
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        // If there is no April Tag detected, we return "nothing"


        for (AprilTagDetection detection : currentDetections) {

            // This checks whether the detection is a single April tag
            if (detection instanceof AprilTagSingleDetection) {

                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                if (singleDet.metadata != null) { // If the metadata is null, the tag is not for BioBuzz
                    detected_tags.add(String.valueOf(singleDet.id));
                }
            } else {
                // Cluster tags are two clusters side by side
                // Look under the hive for an example
                // By detecting two known tags at once, the program can calculate
                // the exact position of the robot on the field
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;

                detected_tags.add(clusterDet.metadata.name);

                // Adding the cluster name to
                if (telemetryOn) {
                    // Tag clusters have specific names, not id's.
                    telemetry.addData("====== Tag Cluster", clusterDet.metadata.name);
                    // Percent tags found is to determine if anything is blocking the tags
                    telemetry.addData("Percent tags found", clusterDet.percentClusterFound);
                    telemetry.addData("Range", detection.ftcPose.range);
                    telemetry.addData("Bearing", detection.ftcPose.bearing);
                    telemetry.addData("Elevation", detection.ftcPose.elevation);
                }


            }
        }


        return detected_tags;
    }

    // Return the tag of a specific name
    public static Optional<AprilTagClusterDetection> get(String name) {
        List<AprilTagDetection> detections = aprilTag.getDetections();

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster_detection = (AprilTagClusterDetection) detection;
                // first_string.equals(other_string) checks if the values of both string match
                // String == other_string checks if they are both the same variable
                // So we must use .equals for String comparisons
                if (name.equals(cluster_detection.metadata.name) || name.equals(cluster_detection.metadata.shortName)) {
                    if (telemetryOn) {
                        telemetry.addLine("Detected tag");
                        if (telemetryOn) {
                            // Tag clusters have specific names, not id's.
                            telemetry.addData("====== Tag Cluster", cluster_detection.metadata.name);
                            // Percent tags found is to determine if anything is blocking the tags
                            telemetry.addData("Percent tags found", cluster_detection.percentClusterFound);
                            telemetry.addData("Range", detection.ftcPose.range);
                            telemetry.addData("Bearing", detection.ftcPose.bearing);
                            telemetry.addData("Elevation", detection.ftcPose.elevation);
                            telemetry.addData("X", detection.ftcPose.x);
                            telemetry.addData("Y", detection.ftcPose.y);
                            telemetry.addData("Z", detection.ftcPose.z);
                        }
                    }
                    return Optional.of(cluster_detection);
                }
            }
        }
        return Optional.empty();
    }

    // TODO make the method check for only shooting april tags
//    public static AprilTagClusterDetection get_shooting_tag() {
//        List<AprilTagDetection> detections = aprilTag.getDetections();
//        AprilTagDetection closest_april_tag = null;
//
//        for (AprilTagDetection detection : detections) {
//            if (detection instanceof AprilTagClusterDetection) {
//                AprilTagClusterDetection cluster_detection = (AprilTagClusterDetection) detection;
//                // first_string.equals(other_string) checks if the values of both string match
//                // String == other_string checks if they are both the same variable
//                // So we must use .equals for String comparisons
//                if (name.equals(cluster_detection.metadata.name)) {
//                    if (closest_april_tag==null){
//                        closest_april_tag = cluster_detection;
//                    }else{
//                        if (closest_april_tag.ftcPose.range>cluster_detection.ftcPose.range){
//                            closest_april_tag = cluster_detection;
//                        }
//                    }
//
//                }
//            }
//        }
//
//        return closest_april_tag;
//    }


    /*
    *
    *
    * The robot will get all detections from the camera.
    * It will then check each detection.
    * If the detection is a cluster (The groups of 4 april tags on the hive)
    *   If we are on blue team
    *       It checks whether the tag is blue scoring or blue audience (The two sides of the hive)
    *       If the absolute value of the roll of the tag (The orientation of the april tag relative to the robot) is less than 100, it is right side up
                It returns the tag
                * Theoretically, a perfectly upside down tag is either 180 or -180 degrees
    *
    * Sometimes the camera cannot detect any tags of the correct color.
    * Because of that, we use Optionals. An optional is an object that stores the desired
    * value--the AprilTagClusterDetection--or null (Optional.empty())
    *
    * Then, we can run code only when the Optional is not empty (not null) by running
    * optional_object.ifPresent(method we want to run)
    * */
    public static Optional<AprilTagClusterDetection> scoringTag(String color) {
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        for (AprilTagDetection detection : currentDetections) {


            if (detection instanceof AprilTagClusterDetection) { // If the detection is of type AprilTagClusterDetection, rather than AprilTagSingleDetection

                // Cluster tags are two clusters side by side
                // Look under the hive for an example
                // By detecting two known tags at once, the program can calculate
                // the exact position of the robot on the field
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection; // Cast it into the cluster type. It is like casting a double to an integer when the double is like 5.0, -10.0, etc


                // -100.0 degrees < clusterDet.ftcPose.roll < 100.0 degrees
                if (clusterDet.ftcPose.roll < 100.0 && clusterDet.ftcPose.roll > -100.0) {

                    // Java is weird
                    // Using == to compare objects does stupid stuff
                    // So we must use Objects.equals(object1, object2) instead of object1==object2
                    if (Objects.equals(color, "blue")) { // If we are on blue team
                        if (Objects.equals(clusterDet.metadata.name, "BLUE AUDIENCE") || Objects.equals(clusterDet.metadata.name, "BLUE SCORING")) { // If the tags are on the blue hive
                            if (telemetryOn) { // We want telemetry turned off in competition to save processing time

                                telemetry.addData("Orientation", clusterDet.ftcPose.roll);
                            }
                            return Optional.of(clusterDet); // Return tag we founded. The optional object will it as the value.
                        }
                    } else if (Objects.equals(color, "red")) { // If we are on red team

                        if (Objects.equals(clusterDet.metadata.name, "RED AUDIENCE") || Objects.equals(clusterDet.metadata.name, "RED SCORING")) { // If the tags are on the red hive
                                if (telemetryOn) { // We want telemetry turned off in competition to save processing time

                                    telemetry.addData("Orientation", clusterDet.ftcPose.roll);
                                }
                                return Optional.of(clusterDet); // Return tag we founded. The optional object will it as the value.



                        }
                    }
                }


            }
        }
        return Optional.empty(); // We did not detect any tags. Null checking annoying, so we use an empty optional instead.

    }

}
