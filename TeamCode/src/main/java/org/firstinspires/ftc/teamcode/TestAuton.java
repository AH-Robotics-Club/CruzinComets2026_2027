package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.mechanisms.Camera;
import org.firstinspires.ftc.teamcode.mechanisms.Constants;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.Optional;


@TeleOp(name = "Testing Alignment")
public class TestAuton extends OpMode {

    private Follower robot;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses
    private final Pose startPose = poseFactory.of(0, 0, 0);

    Pose tag_to_follow;
    Path path_to_tag;
    private double distance_to_tag;
    private Path path;
    private double tag_x;
    private double tag_y;


    @Override
    public void init() {
        Scheduler.reset();
        Camera.init("camera", hardwareMap, telemetry, false);

        robot = Constants.create(hardwareMap);
        robot.setPose(startPose);

        robot.update();


    }

    @Override
    public void start() {
        Scheduler.schedule();

    }

    @Override
    public void loop() {
        robot.update();
        Scheduler.execute();

        Optional<AprilTagClusterDetection> blue_scoring = Camera.get("BLUE AUDIENCE");

//        if (blue_scoring!=null){
//            schedule(autoRoutine(blue_scoring.ftcPose.bearing));
//        }
//        telemetry.addData("Tags", blue_scoring);

        if (gamepad1.dpadUpWasReleased()){
            blue_scoring.ifPresent((tag) -> {
                //String.format("%.2f",
                tag_x=tag.ftcPose.x;
                tag_y=tag.ftcPose.y;

                distance_to_tag = tag.ftcPose.range;


                path = line(robot.pose(), new Pose(tag.ftcPose.x, tag.ftcPose.y)).constant(robot.pose().heading());//.linear(robot.pose().heading(), tag.ftcPose.bearing);



//                Scheduler.schedule(follow(robot, path));
            });


        }


        telemetry.addData("Tag X", String.format("%.2f", tag_x));
        telemetry.addData("Tag Y", String.format("%.2f", tag_y));
        telemetry.addData("Robot pose", robot.pose());
        telemetry.addData("Range", String.format("%.2f", ""));
        telemetry.addData("Path start", robot.pose().toString());
        telemetry.addData("Path end", path.endPose().toString());
        telemetry.update();

    }

}
