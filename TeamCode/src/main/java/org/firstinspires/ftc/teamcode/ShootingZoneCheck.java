package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.vision.FieldLocalizer;

@TeleOp(name = "Mecanum with Box Check", group = "StarterBot")
public class ShootingZoneCheck extends OpMode {

    // Drive motors
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;

    // Intake hardware
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;

    // Outtake placeholder (uncomment once wired and configured on the Robot Controller)
    // private DcMotor outtake = null;

    // Localization
    private FieldLocalizer localizer = null;

    // Power tracking for telemetry
    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;
    private double intakePower;

    // Intake toggle state
    private enum IntakeState {
        ON,
        OFF
    }
    private IntakeState intakeState = IntakeState.OFF;
    private boolean aPressedPrev = false;

    // Shooting zones (4 strips inside the 24x24 box + outside)
    private enum ShootingZone {
        OUTSIDE,
        CLOSEST,
        SECOND_CLOSEST,
        SECOND_FARTHEST,
        FARTHEST
    }

    // Target shooting powers for each part of the field (tune during testing)
    private static final double POWER_CLOSEST         = 0.55;
    private static final double POWER_SECOND_CLOSEST  = 0.70;
    private static final double POWER_SECOND_FARTHEST = 0.85;
    private static final double POWER_FARTHEST        = 1.00;
    private static final double POWER_OUTSIDE         = 0.00;

    // Shooting-box definition in FieldLocalizer's Pedro coordinates (0..144 inches)
    // Converted from FTC (-72, 0) and (-48, -24) using: pedroX = ftcY + 72, pedroY = 72 - ftcX
    private double boxCornerX1 = 66.625;
    private double boxCornerY1 = 144.0;
    private double boxCornerX2 = 42.625;
    private double boxCornerY2 = 120.0;
    private double boundaryTolerance = 0.0;

    @Override
    public void init() {
        // Initialize FieldLocalizer (replace 0.0/1.0/FORWARD/center pose with your calibrated values)
        localizer = new FieldLocalizer();
        localizer.initialize(
                hardwareMap,
                new Pose(72.0, 72.0, 0.0),
                0.0,
                0.0,
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                1.0
        );

        // Initialize drive motors (using StarterBot config names)
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");

        // Initialize intake hardware
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        // Initialize outtake (uncomment if present)
        // outtake = hardwareMap.get(DcMotor.class, "outtake");

        // Set drive motor directions (StarterBot setup)
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        // Set zero power behavior to BRAKE
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        // outtake.setZeroPowerBehavior(BRAKE);

        // Initialize intake servos
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized - Ready for Start");
        telemetry.update();
    }

    @Override
    public void loop() {
        // 0. Update localization
        localizer.update();

        // 1. Mecanum Drive with optional slow-mode (right bumper)
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        double speedScale = gamepad1.right_bumper ? 0.4 : 1.0;

        mecanumDrive(forward * speedScale, strafe * speedScale, rotate * speedScale);

        // 2. Intake toggle (A button)
        boolean aPressedNow = gamepad1.a;
        if (aPressedNow && !aPressedPrev) {
            intakeState = (intakeState == IntakeState.OFF) ? IntakeState.ON : IntakeState.OFF;
        }
        aPressedPrev = aPressedNow;

        intakePower = (intakeState == IntakeState.ON) ? 1.0 : 0.0;
        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        // 3. Shooting Zone Box Check & Partition
        double robotX = getRobotX();
        double robotY = getRobotY();
        boolean inBox = isRobotInBox(
                robotX,
                robotY,
                boxCornerX1,
                boxCornerY1,
                boxCornerX2,
                boxCornerY2,
                boundaryTolerance
        );
        ShootingZone currentZone = inBox
                ? getShootingPartition(robotX, boxCornerX1, boxCornerX2)
                : ShootingZone.OUTSIDE;
        double targetShotPower = getShootingTarget(currentZone);

        // 4. Outtake control placeholder (hold B to shoot using the zone's target power)
        /*
        if (gamepad1.b) {
            outtake.setPower(targetShotPower);
        } else {
            outtake.setPower(0.0);
        }
        */

        // 5. Combined Telemetry
        telemetry.addData("Box Status", inBox ? "INSIDE BOX" : "OUTSIDE BOX");
        telemetry.addData("Partition", currentZone);
        telemetry.addData("Target Shot Power", "%.2f", targetShotPower);
        telemetry.addData("Robot Pose", "X: %.2f, Y: %.2f", robotX, robotY);
        telemetry.addData("Box Corners", "(%.2f, %.2f) to (%.2f, %.2f)",
                boxCornerX1, boxCornerY1, boxCornerX2, boxCornerY2);
        telemetry.addData("Drive Motors", "FL (%.2f), FR (%.2f), BL (%.2f), BR (%.2f)",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.addData("Intake", "State: %s | Power: %.2f", intakeState, intakePower);
        telemetry.update();
    }

    private void mecanumDrive(double forward, double strafe, double rotate) {
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1.0);

        leftFrontPower = (forward + strafe + rotate) / denominator;
        rightFrontPower = (forward - strafe - rotate) / denominator;
        leftBackPower = (forward - strafe + rotate) / denominator;
        rightBackPower = (forward + strafe - rotate) / denominator;

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    private boolean isRobotInBox(
            double x,
            double y,
            double x1,
            double y1,
            double x2,
            double y2,
            double tolerance
    ) {
        double minX = Math.min(x1, x2) - tolerance;
        double maxX = Math.max(x1, x2) + tolerance;
        double minY = Math.min(y1, y2) - tolerance;
        double maxY = Math.max(y1, y2) + tolerance;

        return (x >= minX && x <= maxX) && (y >= minY && y <= maxY);
    }

    // Divides the box along Pedro's X-axis (48.0 to 72.0, corresponding to your original FTC Y-axis)
    private ShootingZone getShootingPartition(double x, double x1, double x2) {
        double boxMinX = Math.min(x1, x2); // 48.0
        double boxMaxX = Math.max(x1, x2); // 72.0
        double stripWidth = (boxMaxX - boxMinX) / 4.0; // 6.0 inches

        if (x >= boxMaxX - stripWidth) {              // 66.0 to 72.0
            return ShootingZone.CLOSEST;
        } else if (x >= boxMaxX - 2.0 * stripWidth) { // 60.0 to 66.0
            return ShootingZone.SECOND_CLOSEST;
        } else if (x >= boxMaxX - 3.0 * stripWidth) { // 54.0 to 60.0
            return ShootingZone.SECOND_FARTHEST;
        } else {                                      // 48.0 to 54.0
            return ShootingZone.FARTHEST;
        }
    }

    private double getShootingTarget(ShootingZone zone) {
        switch (zone) {
            case CLOSEST:
                return POWER_CLOSEST;
            case SECOND_CLOSEST:
                return POWER_SECOND_CLOSEST;
            case SECOND_FARTHEST:
                return POWER_SECOND_FARTHEST;
            case FARTHEST:
                return POWER_FARTHEST;
            case OUTSIDE:
            default:
                return POWER_OUTSIDE;
        }
    }

    // Live localization X value from FieldLocalizer
    private double getRobotX() {
        Pose pose = localizer.getRobotPose();
        return (pose != null) ? pose.x() : 0.0;
    }

    // Live localization Y value from FieldLocalizer
    private double getRobotY() {
        Pose pose = localizer.getRobotPose();
        return (pose != null) ? pose.y() : 0.0;
    }
}