package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedropathing.Constants;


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
    private DcMotorEx outtake;
    private CRServo pollenServo;
    private Limelight3A limelight;

    // Timers & State
    private AutoState state = AutoState.SPIN_UP_FIRST;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private boolean parkAbortTriggered = false;

    // Tuning Constants
    private static final double TARGET_OUTTAKE_VELOCITY = 1600.0; // ticks/sec
    private static final double VELOCITY_TOLERANCE = 50.0;
    private static final double SERVO_STOP_POWER = 0.0;
    private static final double SERVO_SHOOT_POWER = -1.0;
    private static final double SHOT_DURATION_SEC = 1.6;
    private static final double INTAKE_DURATION_SEC = 1.5;
    private static final double AUTO_LENGTH_SEC = 30.0;
    private static final double PARK_RESERVE_SEC = 4.0;

    // Poses (Pedro Pathing 3 PoseFactory in degrees)
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(24.0, 24.0, 0.0);
    private final Pose flowerPose = p.of(48.0, 48.0, 0.0);
    private final Pose shootPose = p.of(24.0, 24.0, 0.0);
    private final Pose parkPose = p.of(60.0, 24.0, 0.0);

    // Pre-built Paths
    private Path toFlowerPath;
    private Path returnToShootPath;
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pollenServo = hardwareMap.get(CRServo.class, "pollenServo");
        pollenServo.setPower(SERVO_STOP_POWER);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();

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
        if (outtake != null) {
            outtake.setVelocity(TARGET_OUTTAKE_VELOCITY);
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
                if (isOuttakeAtSpeed()) {
                    if (pollenServo != null) pollenServo.setPower(SERVO_SHOOT_POWER);
                    stateTimer.reset();
                    state = AutoState.SHOOT_FIRST;
                }
                break;

            case SHOOT_FIRST:
                if (stateTimer.seconds() >= SHOT_DURATION_SEC) {
                    if (pollenServo != null) pollenServo.setPower(SERVO_STOP_POWER);
                    if (outtake != null) outtake.setVelocity(0.0);
                    if (follower != null) follower.follow(toFlowerPath);
                    state = AutoState.GO_TO_FLOWER;
                }
                break;

            case GO_TO_FLOWER:
                if (follower != null && follower.completion() >= 0.99) {
                    stateTimer.reset();
                    state = AutoState.INTAKE_POLLEN;
                }
                break;

            case INTAKE_POLLEN:
                if (stateTimer.seconds() >= INTAKE_DURATION_SEC) {
                    if (outtake != null) outtake.setVelocity(TARGET_OUTTAKE_VELOCITY);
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
                if (outtake != null) outtake.setVelocity(TARGET_OUTTAKE_VELOCITY);
                if (isAprilTagVisible() && isOuttakeAtSpeed()) {
                    if (pollenServo != null) pollenServo.setPower(SERVO_SHOOT_POWER);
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

        telemetry.addData("State", state);
        telemetry.addData("Match Time", "%.1f", matchTimer.seconds());
        telemetry.addData("Outtake Vel", "%.0f", outtake != null ? outtake.getVelocity() : 0.0);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (pollenServo != null) {
            pollenServo.setPower(SERVO_STOP_POWER);
        }
        if (outtake != null) {
            outtake.setVelocity(0.0);
        }
        if (limelight != null) {
            limelight.stop();
        }
    }

    private boolean isOuttakeAtSpeed() {
        return outtake != null && Math.abs(outtake.getVelocity() - TARGET_OUTTAKE_VELOCITY) <= VELOCITY_TOLERANCE;
    }

    private boolean isAprilTagVisible() {
        if (limelight == null) return false;
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid() && result.getFiducialResults() != null && !result.getFiducialResults().isEmpty();
    }

    private void startParkingFromCurrentPose() {
        if (pollenServo != null) pollenServo.setPower(SERVO_STOP_POWER);
        if (outtake != null) outtake.setVelocity(0.0);
        if (follower != null) {
            Pose pose = follower.pose();
            Pose current = (pose != null) ? pose : startPose;
            Path parkPath = line(current, parkPose).linear(current, parkPose);
            follower.follow(parkPath);
        }
        state = AutoState.PARK;
    }
}
