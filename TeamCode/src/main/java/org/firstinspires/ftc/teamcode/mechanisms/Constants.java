package org.firstinspires.ftc.teamcode.mechanisms;


import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static double drive_speed = 0.7; // The percent we multiply the joy stick input by
    public static double dpad_speed = 0.3; // The percent we multiply the dpad input by


    // Each follower variable must be turned into the class, because those classes are implemented in the type needed
    // We need to create the object with its specific configuration
    //    com.pedropathing.localization.Localizer localizer,
    //    com.pedropathing.drivetrain.Drivetrain drivetrain,
    //    com.pedropathing.algorithm.Algorithm algorithm
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("brd");
        c.frontRightName.set("bld");
        c.backLeftName.set("frd");
        c.backRightName.set("fld");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("imu");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.5780460627998893);
        c.yPodOffset.set(-6.4819894625445995);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.19352135737888837);
                Controller secondaryTranslationalForward = Controller.proportional(0.07150097056559467);
                Controller primaryTranslationalLateral = Controller.proportional(0.38245276790277827);
                Controller secondaryTranslationalLateral = Controller.proportional(0.14130607841390622);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.018235721213697494));
                c.brake.set(Controller.proportionalFeedforward(0.015500363031642869));

                c.headingFeedback.set(Controller.proportional(4.499318983010201));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04654873140206238, 0.007479724360464319));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08178004228852695, 0.05181779245648589));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010949840323884444, 0.001557886679605189));

                c.maxAchievableForwardVelocity.set(59.56164923057207);
                c.maxAchievableStrafeVelocity.set(43.91094356585952);
                c.naturalForwardDeceleration.set(37.910975601823495);
                c.naturalStrafeDeceleration.set(60.7492183184235);
            }
    );


}
