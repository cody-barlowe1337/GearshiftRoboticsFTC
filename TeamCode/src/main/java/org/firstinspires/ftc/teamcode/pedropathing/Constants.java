package org.firstinspires.ftc.teamcode.pedropathing; // Note: FirstAuto imports .pedropathing.Constants — make sure the folder/package names match

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("left_front_drive");
        c.frontRightName.set("right_front_drive");
        c.backLeftName.set("left_back_drive");
        c.backRightName.set("right_back_drive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(7.243255254790539);
        c.yPodOffset.set(-1.237055485642801);

        // 2. If pushing the robot LEFT makes Y go negative, change yPodDirection to FORWARD.
        //    If pushing the robot FORWARD makes X go negative, change xPodDirection to REVERSED.
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);

        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2217672742799638);
                Controller secondaryTranslationalForward = Controller.proportional(0.08193708211574212);
                Controller primaryTranslationalLateral = Controller.proportional(0.30337230227006035);
                Controller secondaryTranslationalLateral = Controller.proportional(0.11208795943157557);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01719413471873315));
                c.brake.set(Controller.proportionalFeedforward(0.014615014510923176));

                c.headingFeedback.set(Controller.proportional(4.608129257067002));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05033770433207747, 0.003208978208863491));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07232963731281356, 0.010012223218137783));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010882341490393804, 2.923442753709103E-4));

                c.maxAchievableForwardVelocity.set(53.304744169070965);
                c.maxAchievableStrafeVelocity.set(44.19614579152368);
                c.naturalForwardDeceleration.set(33.095140876733474);
                c.naturalStrafeDeceleration.set(50.612292022772124);
                //c.velocityConstraint.set(10.0);
                c.maxVelocityConstraint.set(15.0);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
