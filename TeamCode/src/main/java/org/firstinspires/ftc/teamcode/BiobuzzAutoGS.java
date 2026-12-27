package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.pedropathing.Constants;
import org.firstinspires.ftc.teamcode.vision.FieldLocalizer;

@SuppressWarnings("unused")
@Autonomous(name = "BiobuzzAutoGS", group = "Autonomous")
public class BiobuzzAutoGS extends OpMode {

    private enum AutoState {
        SPIN_UP_FIRST,
        SHOOT_FIRST,
        GO_TO_FLOWER,
        INTAKE_POLLEN,
        RETURN_TO_SHOOT,
        WAIT_FOR_APRILTAG,
        SHOOT_SECOND,
        PARK,
        DONE
    }

    // Hardware
    private Follower follower;
    private DcMotorEx pollenOuttake;
    private FieldLocalizer localizer;

    // Intake Hardware
    private DcMotorEx intake;
    private CRServo leftIntakeServo;
    private CRServo rightIntakeServo;

    // Timers & State
    private AutoState state = AutoState.SPIN_UP_FIRST;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private boolean parkAbortTriggered = false;

    // Field & Conversion Constants
    public static final double HALF_FIELD = 72.0; // inches (FTC field center to edge)

    // Tuning Constants
    private static final double TARGET_POLLEN_VELOCITY = 1600.0; // ticks/sec; change to wtv is correct
    private static final double VELOCITY_TOLERANCE = 50.0;
    private static final double SHOT_DURATION_SEC = 1.6;
    private static final double INTAKE_DURATION_SEC = 1.5;
    private static final double AUTO_LENGTH_SEC = 30.0;
    private static final double PARK_RESERVE_SEC = 4.0;

    // Poses (Pedro Pathing 3 PoseFactory in degrees)
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(-60.0, -12.0, 0.0);
    private final Pose flowerPose = p.of(48, 48.0, 0.0);
    private final Pose shootPose = p.of(-60.0, -12.0, 0.0);
    private final Pose parkPose = p.of(-36, -66, 270.0);

    // Pre-built Paths
    private Path toFlowerPath;
    private Path returnToShootPath;

    @Override
    public void init() {
        localizer = new FieldLocalizer();
        localizer.initialize(
                hardwareMap,
                startPose,
                0.0,
                0.0,
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                1.0
        );

        // Pedro calls localizer.update() once per follower.update(), including during init_loop().
        follower = new Follower(
                localizer,
                new Mecanum(hardwareMap, Constants.drivetrainConfig),
                new Foresight(Constants.foresightConfig)
        );

        pollenOuttake = hardwareMap.get(DcMotorEx.class, "pollen");
        pollenOuttake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Initialize Intake Hardware
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        setIntakePower(0.0);

        toFlowerPath = line(startPose, flowerPose).linear(startPose, flowerPose);
        returnToShootPath = line(flowerPose, shootPose).linear(flowerPose, shootPose);
    }

    @Override
    public void init_loop() {
        if (follower != null) {
            follower.update();
        }
    }

    @Override
    public void start() {
        matchTimer.reset();
        stateTimer.reset();
        state = AutoState.SPIN_UP_FIRST;
        if (pollenOuttake != null) {
            pollenOuttake.setVelocity(TARGET_POLLEN_VELOCITY);
        }
    }

    @Override
    public void loop() {
        if (follower != null) {
            follower.update();
        }

        // Global park safety check
        if (!parkAbortTriggered
                && state != AutoState.PARK
                && state != AutoState.DONE
                && matchTimer.seconds() >= (AUTO_LENGTH_SEC - PARK_RESERVE_SEC)) {
            parkAbortTriggered = true;
            startParkingFromCurrentPose();
        }

        switch (state) {
            case SPIN_UP_FIRST:
                if (isPollenAtSpeed()) {
                    stateTimer.reset();
                    state = AutoState.SHOOT_FIRST;
                }
                break;

            case SHOOT_FIRST:
                if (stateTimer.seconds() >= SHOT_DURATION_SEC) {
                    if (pollenOuttake != null) pollenOuttake.setVelocity(0.0);
                    if (follower != null) follower.follow(toFlowerPath);
                    state = AutoState.GO_TO_FLOWER;
                }
                break;

            case GO_TO_FLOWER:
                if (follower != null && follower.completion() >= 0.99) {
                    setIntakePower(1.0); // Turning on the intake motor and setting the servo power
                    stateTimer.reset();
                    state = AutoState.INTAKE_POLLEN;
                }
                break;

            case INTAKE_POLLEN:
                if (stateTimer.seconds() >= INTAKE_DURATION_SEC) {
                    setIntakePower(0.0);
                    if (pollenOuttake != null) pollenOuttake.setVelocity(TARGET_POLLEN_VELOCITY);
                    if (follower != null) follower.follow(returnToShootPath);
                    state = AutoState.RETURN_TO_SHOOT;
                }
                break;

            case RETURN_TO_SHOOT:
                if (follower != null && follower.completion() >= 0.99) {
                    //Check for yaw alignment (safety measure) for Apriltag detection
                    state = AutoState.WAIT_FOR_APRILTAG;
                }
                break;

            case WAIT_FOR_APRILTAG:
                if (pollenOuttake != null)
                    pollenOuttake.setVelocity(TARGET_POLLEN_VELOCITY); // Redundant; safety measure
                if (localizer.hasTag() && isPollenAtSpeed()) {
                    stateTimer.reset();
                    state = AutoState.SHOOT_SECOND;
                }
                break;

            case SHOOT_SECOND:
                if (stateTimer.seconds() >= SHOT_DURATION_SEC) {
                    startParkingFromCurrentPose();
                }
                break;

            case PARK:
                if (follower != null && follower.completion() >= 0.99) {
                    state = AutoState.DONE;
                }
                break;

            case DONE:
                break;
        }

        Pose pose = localizer.getRobotPose();
        telemetry.addData("Pose", "X: %.1f, Y: %.1f, heading: %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("AprilTags", localizer.getTagInfo().size());
        telemetry.addData("State", state);
        telemetry.addData("Match Time", "%.1f", matchTimer.seconds());
        telemetry.addData("Pollen Vel", "%.0f", pollenOuttake != null ? pollenOuttake.getVelocity() : 0.0);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (pollenOuttake != null) {
            pollenOuttake.setVelocity(0.0);
        }
        setIntakePower(0.0);
        if (localizer != null) {
            localizer.stop();
        }
    }

    private void setIntakePower(double power) {
        if (intake != null) {
            intake.setPower(power);
        }
        if (leftIntakeServo != null) {
            leftIntakeServo.setPower(power);
        }
        if (rightIntakeServo != null) {
            rightIntakeServo.setPower(power);
        }
    }

    private boolean isPollenAtSpeed() {
        return pollenOuttake != null && Math.abs(pollenOuttake.getVelocity() - TARGET_POLLEN_VELOCITY) <= VELOCITY_TOLERANCE;
    }

    private void startParkingFromCurrentPose() {
        if (pollenOuttake != null) pollenOuttake.setVelocity(0.0);
        setIntakePower(0.0);
        if (follower != null) {
            Pose pose = follower.pose();
            Pose current = (pose != null) ? pose : startPose;
            Path parkPath = line(current, parkPose).linear(current, parkPose);
            follower.follow(parkPath);
        }
        state = AutoState.PARK;
    }

    // =========================================================================
    // Coordinate Conversion System (FTC Limelight 3A <-> Pedro Pathing)
    // =========================================================================

    /**
     * Converts FTC field coordinates (inches from center (0,0)) to Pedro Pathing Pose (inches [0, 144]).
     * <p>
     * pedroX = ftcY + 72.0
     * pedroY = 72.0 - ftcX
     *
     * @param ftcX      FTC X coordinate in inches
     * @param ftcY      FTC Y coordinate in inches
     * @param ftcYawDeg FTC Yaw/Heading in degrees
     * @return Pedro Pathing Pose (x, y, heading in radians)
     */
    public static Pose ftcToPedroPose(double ftcX, double ftcY, double ftcYawDeg) {
        double pedroX = ftcY + HALF_FIELD;
        double pedroY = HALF_FIELD - ftcX;
        double pedroHeading = ftcYawToPedroHeading(ftcYawDeg);
        return new Pose(pedroX, pedroY, pedroHeading);
    }

    /**
     * Converts FTC Pose2D to Pedro Pathing Pose.
     *
     * @param ftcPose FTC Pose2D
     * @return Pedro Pathing Pose
     */
    public static Pose ftcToPedroPose(Pose2D ftcPose) {
        if (ftcPose == null) return null;
        return ftcToPedroPose(
                ftcPose.getX(DistanceUnit.INCH),
                ftcPose.getY(DistanceUnit.INCH),
                ftcPose.getHeading(AngleUnit.DEGREES)
        );
    }

    /**
     * Converts Limelight 3A Pose3D (AprilTag / MegaTag2 pose) to Pedro Pathing Pose.
     *
     * @param botPose FTC Pose3D from Limelight 3A
     * @return Pedro Pathing Pose (x, y, heading in radians), or null if botPose is invalid.
     */
    public static Pose ftcToPedroPose(Pose3D botPose) {
        if (botPose == null) return null;
        Position pos = botPose.getPosition().toUnit(DistanceUnit.INCH);
        if (!Double.isFinite(pos.x) || !Double.isFinite(pos.y)) return null;

        double pedroX = pos.y + HALF_FIELD;
        double pedroY = HALF_FIELD - pos.x;
        YawPitchRollAngles orientation = botPose.getOrientation();
        double ftcYawDeg = (orientation != null) ? orientation.getYaw(AngleUnit.DEGREES) : 0.0;
        double pedroHeading = ftcYawToPedroHeading(ftcYawDeg);
        return new Pose(pedroX, pedroY, pedroHeading);
    }

    /**
     * Converts Pedro Pathing Pose (inches [0, 144], radians) to FTC Pose2D (inches [-72, 72], degrees).
     * <p>
     * ftcX = 72.0 - pedroY
     * ftcY = pedroX - 72.0
     *
     * @param pedroPose Pedro Pathing Pose
     * @return FTC Pose2D
     */
    public static Pose2D pedroToFtcPose(Pose pedroPose) {
        if (pedroPose == null) return null;
        return pedroToFtcPose(pedroPose.x(), pedroPose.y(), pedroPose.heading());
    }

    /**
     * Converts Pedro Pathing coordinates to FTC Pose2D.
     *
     * @param pedroX          Pedro X coordinate in inches
     * @param pedroY          Pedro Y coordinate in inches
     * @param pedroHeadingRad Pedro heading in radians
     * @return FTC Pose2D
     */
    public static Pose2D pedroToFtcPose(double pedroX, double pedroY, double pedroHeadingRad) {
        double ftcX = HALF_FIELD - pedroY;
        double ftcY = pedroX - HALF_FIELD;
        double ftcYawDeg = pedroHeadingToFtcYaw(pedroHeadingRad);
        return new Pose2D(DistanceUnit.INCH, ftcX, ftcY, AngleUnit.DEGREES, ftcYawDeg);
    }

    /**
     * Converts Pedro heading (radians) to FTC field yaw (degrees [-180, 180]).
     *
     * @param pedroHeadingRad Pedro heading in radians
     * @return FTC Yaw in degrees
     */
    public static double pedroHeadingToFtcYaw(double pedroHeadingRad) {
        return AngleUnit.normalizeDegrees(Math.toDegrees(pedroHeadingRad + Math.PI / 2.0));
    }

    /**
     * Converts FTC field yaw (degrees) to Pedro heading (radians).
     *
     * @param ftcYawDeg FTC Yaw in degrees
     * @return Pedro heading in radians
     */
    public static double ftcYawToPedroHeading(double ftcYawDeg) {
        double rad = Math.toRadians(ftcYawDeg) - Math.PI / 2.0;
        return AngleUnit.normalizeRadians(rad);
    }
}
