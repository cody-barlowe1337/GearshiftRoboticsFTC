package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * This file includes a teleop (driver-controlled) file for the Mecanum Drive goBILDA® StarterBot Base
 * Chassis/Intake for the 2026-2027 FIRST® Tech Challenge. It leverages a mecanum drive system for
 * robot mobility, one motor driving an intake roller, and two servos which pull elements out of corners.
 */

@TeleOp(name = "Mecanum", group = "StarterBot")
//@Disabled
public class Mecanum extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;

    // Outtake hardware
    private DcMotorEx pollenMotor = null;
    private DcMotorEx nectarMotor = null;
    private CRServo pollenServo = null;
    private CRServo nectarServo = null;

    // Outtake motor speeds (fraction of max speed)
    private static final double POLLEN_SPEED = 0.56;
    private static final double NECTAR_SPEED = 0.84;
    // Servo powers: negative = counterclockwise, positive = clockwise
    private static final double POLLEN_SERVO_POWER = -1.0;
    private static final double NECTAR_SERVO_POWER = 1.0;
    // Motors count as "at speed" once within this fraction of their target velocity
    private static final double AT_SPEED_TOLERANCE = 0.95;
    // Safety fallback: start the servos anyway after this many seconds of spin-up
    private static final double SPIN_UP_TIMEOUT_SEC = 2.0;

    // Set up a variable for each drive wheel to save power level for telemetry.
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.
    double intakePower;

    private enum IntakeState {
        ON,
        OFF

    }

    private IntakeState intakeState = IntakeState.OFF;
    private boolean aPressedPrev = false;

    private enum OuttakeState {
        OFF,
        SPINNING_UP,
        RUNNING
    }

    private OuttakeState outtakeState = OuttakeState.OFF;
    private boolean squarePressedPrev = false;
    private final ElapsedTime spinUpTimer = new ElapsedTime();

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        pollenMotor = hardwareMap.get(DcMotorEx.class, "pollen");
        nectarMotor = hardwareMap.get(DcMotorEx.class, "nectar");
        pollenServo = hardwareMap.get(CRServo.class, "pollen_servo");
        nectarServo = hardwareMap.get(CRServo.class, "nectar_servo");

        /*
         * Run the outtake motors with encoder velocity control so that setPower() holds a
         * consistent speed (as a fraction of max) and we can read back the actual velocity.
         */
        pollenMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectarMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        pollenServo.setPower(0);
        nectarServo.setPower(0);

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        /*
         * set Feeders to an initial value to initialize the servo controller
         */
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);

        /*
         * Much like our drivetrain motors, we set the right intake servo to reverse so that both
         * servos work to pull elements into the intake.
         */
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        /*
         * Here we call a function called mecanumDrive. The mecanumDrive function takes the input from
         * the joysticks, and applies power to the drive motors to move the robot as requested
         * by the driver. Moving the left joystick forwards/back moves all motors forwards/back,
         * moving the right joystick left/right rotates the robot clockwise or counterclockwise,
         * and moving the left joystick left moves the motors in the right way to create a sideways
         * "strafe" movement. Combinations of these inputs can be used to create more complex maneuvers.
         * Note, moving the joystick forward on most gamepads results in a negative signal, so
         * we invert it before passing it to the function.
         */
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        boolean aPressedNow = gamepad1.a;

        if (aPressedNow && !aPressedPrev) {
            if (intakeState == IntakeState.OFF) {
                intakeState = IntakeState.ON;
            } else {
                intakeState = IntakeState.OFF;
            }
        }

        switch(intakeState) {
            case ON:
                intakePower = 1.0;
                break;
            case OFF:
                intakePower = 0.0;
                break;
        }

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        aPressedPrev = aPressedNow;

        /*
         * Outtake: pressing square toggles the outtake on/off. When turned on, the pollen and
         * nectar motors spin up first; once both reach their target speed the servos start.
         */
        boolean squarePressedNow = gamepad1.square;
        if (squarePressedNow && !squarePressedPrev) {
            if (outtakeState == OuttakeState.OFF) {
                outtakeState = OuttakeState.SPINNING_UP;
                spinUpTimer.reset();
            } else {
                outtakeState = OuttakeState.OFF;
            }
        }
        squarePressedPrev = squarePressedNow;

        double pollenTarget = POLLEN_SPEED * pollenMotor.getMotorType().getAchieveableMaxTicksPerSecond();
        double nectarTarget = NECTAR_SPEED * nectarMotor.getMotorType().getAchieveableMaxTicksPerSecond();

        switch (outtakeState) {
            case OFF:
                pollenMotor.setPower(0);
                nectarMotor.setPower(0);
                pollenServo.setPower(0);
                nectarServo.setPower(0);
                break;
            case SPINNING_UP:
                pollenMotor.setPower(POLLEN_SPEED);
                nectarMotor.setPower(NECTAR_SPEED);
                pollenServo.setPower(0);
                nectarServo.setPower(0);
                boolean pollenAtSpeed = Math.abs(pollenMotor.getVelocity()) >= pollenTarget * AT_SPEED_TOLERANCE;
                boolean nectarAtSpeed = Math.abs(nectarMotor.getVelocity()) >= nectarTarget * AT_SPEED_TOLERANCE;
                if ((pollenAtSpeed && nectarAtSpeed) || spinUpTimer.seconds() > SPIN_UP_TIMEOUT_SEC) {
                    outtakeState = OuttakeState.RUNNING;
                }
                break;
            case RUNNING:
                pollenMotor.setPower(POLLEN_SPEED);
                nectarMotor.setPower(NECTAR_SPEED);
                pollenServo.setPower(POLLEN_SERVO_POWER);
                nectarServo.setPower(NECTAR_SERVO_POWER);
                break;
        }

        /*
         * Show motor powers on the Driver Station via telemetry.
         */
        telemetry.addData("Motors", "FL (%.2f), FR (%.2f), BL(%.2f), BR(%.2f)",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.addData("Servos", "SPower (%.2f)", intakePower, intakePower);
        telemetry.addData("Outtake", outtakeState);
        telemetry.addData("Pollen vel", "%.0f / %.0f tps", pollenMotor.getVelocity(), pollenTarget);
        telemetry.addData("Nectar vel", "%.0f / %.0f tps", nectarMotor.getVelocity(), nectarTarget);

    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        pollenMotor.setPower(0);
        nectarMotor.setPower(0);
        pollenServo.setPower(0);
        nectarServo.setPower(0);
    }

    void mecanumDrive(double forward, double strafe, double rotate){

        /* the denominator is the largest motor power (absolute value) or 1
         * This ensures all the powers maintain the same ratio,
         * but only if at least one is out of the range [-1, 1]
         */
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);

        leftFrontPower = (forward + strafe + rotate) / denominator;
        rightFrontPower = (forward - strafe - rotate) / denominator;
        leftBackPower = (forward - strafe + rotate) / denominator;
        rightBackPower = (forward + strafe - rotate) / denominator;

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);

    }
}