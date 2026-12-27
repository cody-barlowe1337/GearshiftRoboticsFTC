package org.firstinspires.ftc.teamcode.vision;

// Limelight
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

// Pinpoint
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

// FTC navigation
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// Pedro Pathing 3.x
import com.pedropathing.math.Pose;

// Java utilities
import java.util.List;
import java.util.ArrayList;
import java.util.Collections;
import java.util.ArrayDeque;
import java.util.Deque;

public class FieldLocalizer {

    // Hardware
    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;

    // Limelight configuration
    private final int pipeline = 3;
    private final int pollRate = 90;

    // Field configuration
    private final double halfField = 72.0;
    private final double fieldMargin = 6.0;

    // Robot poses
    private Pose robotPose;
    private Pose odoPose;
    private Pose previousOdoPose;
    private Pose mt2Pose;

    // Fused position
    private double x;
    private double y;
    private double heading;

    // Odometry displacement
    private double deltaX;
    private double deltaY;

    // Robot velocity
    private double velocityX;
    private double velocityY;
    private double angularVelocity;

    // Kalman filter covariance
    private double px = 1.0;
    private double py = 1.0;

    // Process noise
    private double qx;
    private double qy;

    // Measurement noise
    private double rx = 4.0;
    private double ry = 4.0;

    // Kalman gain
    private double kx;
    private double ky;

    // Measurement innovation
    private double innovationX;
    private double innovationY;

    // Accumulated process noise
    private double cumulativeQx;
    private double cumulativeQy;

    // Kalman filter tuning
    private final double initialVariance = 1.0;
    private final double defaultVisionVariance = 4.0;
    private final double minVisionStdDev = 1.0;

    private final double movementNoise = 0.01;
    private final double timeNoise = 0.02;

    // Mahalanobis gate for 2D measurements
    private final double gate = 9.21;

    private double mahalanobisSquared;

    // AprilTag detection
    private LLResult result;

    private List<LLResultTypes.FiducialResult> detectedTags =
            Collections.emptyList();

    private boolean hasTag;
    private boolean visionAccepted;
    private boolean pinpointReady;

    private int tagCount;
    private int localizationTagCount;

    private double averageTagDistance;
    private double averageTagArea;
    private double tagSpan;

    private double[] mt2StdDev;

    private String rejectionReason = "";

    // Camera frame tracking
    private double lastFrameTimestamp = Double.NaN;

    private long frameFirstSeenTime;
    private long lastAcceptedCaptureTime;

    // Time tracking
    private long previousUpdateTime;
    private long currentUpdateTime;
    private long captureTime;
    private long resetTime;

    private double deltaTime;
    private double latencyMs;

    // Measurement validation
    private final double maxFrameAgeMs = 150.0;
    private final double maxYawRate = Math.toRadians(120);

    // Odometry history duration: 1 second
    private final long historyDurationNs = 1_000_000_000L;

    // History array indices
    private final int timeIndex = 0;
    private final int odoXIndex = 1;
    private final int odoYIndex = 2;
    private final int qxIndex = 3;
    private final int qyIndex = 4;
    private final int yawRateIndex = 5;

    /*
     * Each history entry contains:
     *
     * [timestamp, odoX, odoY,
     *  cumulativeQx, cumulativeQy, angularVelocity]
     */

    private final Deque<double[]> poseHistory =
            new ArrayDeque<>();


    // =====================================================
    // 1. INITIALIZE
    // =====================================================

    public void initialize(
            HardwareMap hardwareMap,
            Pose startPose,
            double xOffsetMm,
            double yOffsetMm,
            GoBildaPinpointDriver.EncoderDirection xDirection,
            GoBildaPinpointDriver.EncoderDirection yDirection,
            double yawScalar
    ) {

        // Initialize Pinpoint
        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        // Configure existing calibrated odometry offsets
        pinpoint.setOffsets(
                xOffsetMm,
                yOffsetMm,
                DistanceUnit.MM
        );

        // Configure goBILDA four-bar odometry pods
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods
                        .goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                xDirection,
                yDirection
        );

        pinpoint.setYawScalar(yawScalar);

        // Robot must remain stationary during calibration
        pinpoint.resetPosAndIMU();

        long calibrationStart = System.nanoTime();

        // Wait for Pinpoint calibration
        do {
            pinpoint.update();

            pinpointReady =
                    pinpoint.getDeviceStatus()
                            == GoBildaPinpointDriver.DeviceStatus.READY;

            if (pinpointReady) {
                break;
            }

            try {
                Thread.sleep(10);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();

                throw new IllegalStateException(
                        "Pinpoint calibration interrupted", e
                );
            }

        } while (
                System.nanoTime() - calibrationStart
                        < 2_000_000_000L
        );

        if (!pinpointReady) {
            throw new IllegalStateException(
                    "Pinpoint failed to initialize: "
                            + pinpoint.getDeviceStatus()
            );
        }

        // Initialize Limelight
        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.setPollRateHz(pollRate);
        limelight.pipelineSwitch(pipeline);

        lastFrameTimestamp = Double.NaN;

        // Establish starting pose
        setPose(startPose);

        // Start Limelight polling
        limelight.start();

        // Convert Pedro heading to FTC field heading
        double ftcYaw = AngleUnit.normalizeDegrees(
                Math.toDegrees(heading + Math.PI / 2)
        );

        // Supply initial heading to MegaTag2
        limelight.updateRobotOrientation(ftcYaw);
    }


    // =====================================================
    // 2. UPDATE
    // =====================================================

    public void update() {

        // Reset frame-specific diagnostics
        visionAccepted = false;
        mt2Pose = null;

        kx = 0;
        ky = 0;

        innovationX = 0;
        innovationY = 0;
        mahalanobisSquared = 0;

        rejectionReason = "";


        // -------------------------------------------------
        // Step 1: Read Pinpoint
        // -------------------------------------------------

        pinpoint.update();

        currentUpdateTime = System.nanoTime();

        pinpointReady =
                pinpoint.getDeviceStatus()
                        == GoBildaPinpointDriver.DeviceStatus.READY;

        Pose2D rawPose = pinpoint.getPosition();

        // FTC Pose2D still uses getX(), getY(), getHeading()
        double odoX = rawPose.getX(DistanceUnit.INCH);
        double odoY = rawPose.getY(DistanceUnit.INCH);

        double odoHeading =
                rawPose.getHeading(AngleUnit.RADIANS);

        pinpointReady = pinpointReady
                && Double.isFinite(odoX)
                && Double.isFinite(odoY)
                && Double.isFinite(odoHeading);

        if (pinpointReady) {

            velocityX = pinpoint.getVelX(DistanceUnit.INCH);
            velocityY = pinpoint.getVelY(DistanceUnit.INCH);

            angularVelocity = pinpoint.getHeadingVelocity(
                    UnnormalizedAngleUnit.RADIANS
            );

            // Heading comes exclusively from Pinpoint
            heading = odoHeading;

            odoPose = new Pose(odoX, odoY, heading);


            // ---------------------------------------------
            // Step 2: Calculate odometry displacement
            // ---------------------------------------------

            // Pedro Pathing 3.x Pose methods
            deltaX = odoPose.x() - previousOdoPose.x();
            deltaY = odoPose.y() - previousOdoPose.y();

            deltaTime =
                    (currentUpdateTime - previousUpdateTime)
                            / 1e9;

            deltaTime = Math.max(0, deltaTime);

            previousOdoPose = odoPose;
            previousUpdateTime = currentUpdateTime;


            // ---------------------------------------------
            // Step 3: Kalman prediction
            // ---------------------------------------------

            // Preserve all previous vision corrections
            x += deltaX;
            y += deltaY;

            double distanceMoved = Math.hypot(deltaX, deltaY);

            // Increase process noise with motion and time
            qx = movementNoise * distanceMoved
                    + timeNoise * deltaTime;

            qy = qx;

            // Predict covariance
            px += qx;
            py += qy;

            cumulativeQx += qx;
            cumulativeQy += qy;


            // ---------------------------------------------
            // Step 4: Save timestamped odometry history
            // ---------------------------------------------

            poseHistory.addLast(new double[] {
                    currentUpdateTime,
                    odoX,
                    odoY,
                    cumulativeQx,
                    cumulativeQy,
                    angularVelocity
            });

            // Remove history older than one second
            while (!poseHistory.isEmpty()
                    && currentUpdateTime
                    - poseHistory.peekFirst()[timeIndex]
                    > historyDurationNs) {

                poseHistory.removeFirst();
            }

            // Always update robot pose, even without tags
            robotPose = new Pose(x, y, heading);


            // ---------------------------------------------
            // Step 5: Send heading to MegaTag2
            // ---------------------------------------------

            double ftcYaw = AngleUnit.normalizeDegrees(
                    Math.toDegrees(heading + Math.PI / 2)
            );

            limelight.updateRobotOrientation(ftcYaw);

        } else {

            // Pinpoint heading is not reliable
            velocityX = 0;
            velocityY = 0;
            angularVelocity = 0;

            poseHistory.clear();

            rejectionReason = "Pinpoint not ready";
        }


        // -------------------------------------------------
        // Step 6: Read Limelight
        // -------------------------------------------------

        result = limelight.getLatestResult();

        if (result == null) {
            hasTag = false;
            tagCount = 0;
            detectedTags = Collections.emptyList();

            rejectionReason = "No Limelight result";
            return;
        }

        double frameTimestamp = result.getTimestamp();
        long readTime = System.nanoTime();

        if (!Double.isFinite(frameTimestamp)) {
            hasTag = false;
            tagCount = 0;
            detectedTags = Collections.emptyList();

            rejectionReason = "Invalid frame timestamp";
            return;
        }

        // Only process each unique camera frame once
        boolean newFrame =
                frameTimestamp != lastFrameTimestamp;

        if (newFrame) {
            lastFrameTimestamp = frameTimestamp;
            frameFirstSeenTime = readTime;
        }


        // -------------------------------------------------
        // Step 7: Calculate frame latency
        // -------------------------------------------------

        double timeSinceFirstSeen =
                (readTime - frameFirstSeenTime) / 1e6;

        double staleness = Math.max(
                result.getStaleness(),
                timeSinceFirstSeen
        );

        staleness = Math.max(0, staleness);

        double captureLatency = result.getCaptureLatency();
        double targetingLatency = result.getTargetingLatency();

        latencyMs = staleness
                + captureLatency
                + targetingLatency;

        // Reject stale or invalid camera measurements
        if (!Double.isFinite(latencyMs)
                || latencyMs < 0
                || latencyMs > maxFrameAgeMs) {

            hasTag = false;
            tagCount = 0;
            detectedTags = Collections.emptyList();

            rejectionReason = "Stale or invalid frame";
            return;
        }

        // Estimate image capture time in nanoseconds
        captureTime = readTime
                - (long) (latencyMs * 1_000_000);


        // -------------------------------------------------
        // Step 8: Validate result and pipeline
        // -------------------------------------------------

        if (!result.isValid()
                || result.getPipelineIndex() != pipeline) {

            hasTag = false;
            tagCount = 0;
            detectedTags = Collections.emptyList();

            rejectionReason =
                    "Invalid result or incorrect pipeline";

            return;
        }

        // Reject measurements captured before setPose()
        if (captureTime <= resetTime) {
            hasTag = false;
            tagCount = 0;
            detectedTags = Collections.emptyList();

            rejectionReason = "Frame before pose reset";
            return;
        }


        // -------------------------------------------------
        // Step 9: Retrieve all visible AprilTags
        // -------------------------------------------------

        if (newFrame) {

            List<LLResultTypes.FiducialResult> tags =
                    result.getFiducialResults();

            if (tags != null) {
                detectedTags = Collections.unmodifiableList(
                        new ArrayList<>(tags)
                );
            } else {
                detectedTags = Collections.emptyList();
            }

            tagCount = detectedTags.size();
            hasTag = tagCount > 0;

            // Retrieve AprilTag group information
            localizationTagCount = result.getBotposeTagCount();

            averageTagDistance =
                    result.getBotposeAvgDist() / 0.0254;

            tagSpan = result.getBotposeSpan() / 0.0254;
            averageTagArea = result.getBotposeAvgArea();
        }

        if (!hasTag) {
            rejectionReason = "No AprilTags";
            return;
        }

        if (!newFrame) {
            rejectionReason = "Duplicate frame";
            return;
        }

        if (!pinpointReady) {
            rejectionReason = "Pinpoint not ready";
            return;
        }

        if (localizationTagCount <= 0) {
            rejectionReason = "No reported pose tags";
            return;
        }

        // Do not accept out-of-order vision measurements
        if (captureTime <= lastAcceptedCaptureTime) {
            rejectionReason = "Out-of-order frame";
            return;
        }

        // Reject measurements during rapid rotation
        if (!Double.isFinite(angularVelocity)
                || Math.abs(angularVelocity) > maxYawRate) {

            rejectionReason = "Excessive angular velocity";
            return;
        }


        // -------------------------------------------------
        // Step 10: Retrieve MegaTag2 robot pose
        // -------------------------------------------------

        Pose3D botPose = result.getBotpose_MT2();

        if (botPose == null) {
            rejectionReason = "Missing MT2 pose";
            return;
        }

        Position position = botPose.getPosition()
                .toUnit(DistanceUnit.INCH);

        double ftcX = position.x;
        double ftcY = position.y;

        if (!Double.isFinite(ftcX)
                || !Double.isFinite(ftcY)) {

            rejectionReason = "Non-finite MT2 position";
            return;
        }


        // -------------------------------------------------
        // Step 11: Convert FTC coordinates to Pedro
        // -------------------------------------------------

        double visionX = ftcY + halfField;
        double visionY = halfField - ftcX;

        // Reject impossible field positions
        if (visionX < -fieldMargin
                || visionX > 2 * halfField + fieldMargin
                || visionY < -fieldMargin
                || visionY > 2 * halfField + fieldMargin) {

            rejectionReason = "MT2 pose outside field";
            return;
        }

        // Ignore MT2 heading
        mt2Pose = new Pose(visionX, visionY, heading);


        // -------------------------------------------------
        // Step 12: Calculate MT2 measurement noise
        // -------------------------------------------------

        // Default measurement variance: 4 square inches
        rx = defaultVisionVariance;
        ry = defaultVisionVariance;

        mt2StdDev = result.getStddevMt2();

        if (mt2StdDev != null && mt2StdDev.length >= 2) {

            // Convert meters to inches
            // Swap X and Y for Pedro coordinate conversion
            double sigmaX = mt2StdDev[1] / 0.0254;
            double sigmaY = mt2StdDev[0] / 0.0254;

            if (Double.isFinite(sigmaX)
                    && Double.isFinite(sigmaY)
                    && sigmaX > 0
                    && sigmaY > 0) {

                // Prevent excessive confidence in vision
                sigmaX = Math.max(sigmaX, minVisionStdDev);
                sigmaY = Math.max(sigmaY, minVisionStdDev);

                rx = sigmaX * sigmaX;
                ry = sigmaY * sigmaY;
            }
        }

        if (!Double.isFinite(rx)
                || !Double.isFinite(ry)) {

            rejectionReason = "Invalid MT2 uncertainty";
            return;
        }


        // -------------------------------------------------
        // Step 13: Find historical odometry readings
        // -------------------------------------------------

        if (poseHistory.size() < 2) {
            rejectionReason = "Insufficient pose history";
            return;
        }

        // Ensure the estimated capture time is in history
        if (captureTime < poseHistory.peekFirst()[timeIndex]
                || captureTime > poseHistory.peekLast()[timeIndex]) {

            rejectionReason = "Capture outside history";
            return;
        }

        double[] before = null;
        double[] after = null;

        // Find readings immediately before and after capture
        for (double[] entry : poseHistory) {

            if (entry[timeIndex] <= captureTime) {
                before = entry;
            }

            if (entry[timeIndex] >= captureTime) {
                after = entry;
                break;
            }
        }

        if (before == null || after == null) {
            rejectionReason = "Missing historical pose";
            return;
        }


        // -------------------------------------------------
        // Step 14: Interpolate historical odometry
        // -------------------------------------------------

        double timeDifference =
                after[timeIndex] - before[timeIndex];

        double fraction = 0;

        if (timeDifference > 0) {
            fraction =
                    (captureTime - before[timeIndex])
                            / timeDifference;
        }

        fraction = Math.max(0, Math.min(1, fraction));

        // Interpolate odometry X and Y at image capture
        double historicalOdoX = before[odoXIndex]
                + fraction * (
                after[odoXIndex] - before[odoXIndex]
        );

        double historicalOdoY = before[odoYIndex]
                + fraction * (
                after[odoYIndex] - before[odoYIndex]
        );

        // Interpolate accumulated process noise
        double historicalQx = before[qxIndex]
                + fraction * (
                after[qxIndex] - before[qxIndex]
        );

        double historicalQy = before[qyIndex]
                + fraction * (
                after[qyIndex] - before[qyIndex]
        );

        // Check rotational speed around image capture time
        double historicalYawRate = Math.max(
                Math.abs(before[yawRateIndex]),
                Math.abs(after[yawRateIndex])
        );

        if (!Double.isFinite(historicalYawRate)
                || historicalYawRate > maxYawRate) {

            rejectionReason = "Rapid rotation at capture";
            return;
        }


        // -------------------------------------------------
        // Step 15: Compensate for latency
        // -------------------------------------------------

        // Pedro Pathing 3.x Pose accessors
        double movementSinceCaptureX =
                odoPose.x() - historicalOdoX;

        double movementSinceCaptureY =
                odoPose.y() - historicalOdoY;

        // Reconstruct predicted fused position at capture
        double predictedXAtCapture =
                x - movementSinceCaptureX;

        double predictedYAtCapture =
                y - movementSinceCaptureY;

        // Calculate process noise added since capture
        double qxAfterCapture = Math.max(
                0, cumulativeQx - historicalQx
        );

        double qyAfterCapture = Math.max(
                0, cumulativeQy - historicalQy
        );

        // Reconstruct covariance at image capture
        double pxAtCapture = Math.max(
                1e-9, px - qxAfterCapture
        );

        double pyAtCapture = Math.max(
                1e-9, py - qyAfterCapture
        );


        // -------------------------------------------------
        // Step 16: Calculate Kalman innovation
        // -------------------------------------------------

        innovationX = mt2Pose.x() - predictedXAtCapture;
        innovationY = mt2Pose.y() - predictedYAtCapture;

        // Innovation covariance
        double sx = pxAtCapture + rx;
        double sy = pyAtCapture + ry;


        // -------------------------------------------------
        // Step 17: Mahalanobis outlier rejection
        // -------------------------------------------------

        mahalanobisSquared =
                innovationX * innovationX / sx
                        + innovationY * innovationY / sy;

        if (!Double.isFinite(mahalanobisSquared)
                || mahalanobisSquared > gate) {

            rejectionReason = "Mahalanobis rejection";
            return;
        }


        // -------------------------------------------------
        // Step 18: Calculate Kalman gain
        // -------------------------------------------------

        kx = pxAtCapture / sx;
        ky = pyAtCapture / sy;


        // -------------------------------------------------
        // Step 19: Apply Kalman correction
        // -------------------------------------------------

        // Correct historical robot position
        double correctedXAtCapture =
                predictedXAtCapture + kx * innovationX;

        double correctedYAtCapture =
                predictedYAtCapture + ky * innovationY;

        // Propagate corrected pose to current time
        x = correctedXAtCapture + movementSinceCaptureX;
        y = correctedYAtCapture + movementSinceCaptureY;

        // Correct historical covariance
        double correctedPx = (1 - kx) * pxAtCapture;
        double correctedPy = (1 - ky) * pyAtCapture;

        // Restore process noise accumulated since capture
        px = correctedPx + qxAfterCapture;
        py = correctedPy + qyAfterCapture;


        // -------------------------------------------------
        // Step 20: Store final fused pose
        // -------------------------------------------------

        robotPose = new Pose(x, y, heading);

        visionAccepted = true;
        lastAcceptedCaptureTime = captureTime;

        rejectionReason = "";
    }


    // =====================================================
    // 3. GET ROBOT POSE
    // =====================================================

    public Pose getRobotPose() {
        return robotPose;
    }


    // =====================================================
    // 4. SET ROBOT POSE
    // =====================================================

    public void setPose(Pose pose) {

        // Reset Pinpoint position
        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        pose.x(),
                        pose.y(),
                        AngleUnit.RADIANS,
                        pose.heading()
                )
        );

        // Reset fused position
        x = pose.x();
        y = pose.y();
        heading = pose.heading();

        robotPose = new Pose(x, y, heading);

        odoPose = robotPose;
        previousOdoPose = robotPose;
        mt2Pose = null;

        // Reset covariance
        px = initialVariance;
        py = initialVariance;

        qx = 0;
        qy = 0;

        rx = defaultVisionVariance;
        ry = defaultVisionVariance;

        kx = 0;
        ky = 0;

        innovationX = 0;
        innovationY = 0;

        mahalanobisSquared = 0;

        cumulativeQx = 0;
        cumulativeQy = 0;

        // Reset motion
        deltaX = 0;
        deltaY = 0;

        velocityX = 0;
        velocityY = 0;
        angularVelocity = 0;

        deltaTime = 0;

        // Reset timestamps
        resetTime = System.nanoTime();

        previousUpdateTime = resetTime;
        currentUpdateTime = resetTime;
        lastAcceptedCaptureTime = resetTime;

        // Clear previous odometry history
        poseHistory.clear();

        poseHistory.addLast(new double[] {
                resetTime,
                x,
                y,
                cumulativeQx,
                cumulativeQy,
                0
        });

        // Clear previous AprilTag information
        detectedTags = Collections.emptyList();

        tagCount = 0;
        localizationTagCount = 0;

        averageTagDistance = 0;
        averageTagArea = 0;
        tagSpan = 0;

        mt2StdDev = null;

        hasTag = false;
        visionAccepted = false;

        rejectionReason = "I have no clue";
    }


    // =====================================================
    // 5. CHECK IF APRILTAGS ARE VISIBLE
    // =====================================================

    public boolean hasTag() {
        return hasTag;
    }


    // =====================================================
    // 6. RETURN ALL DETECTED APRILTAGS
    // =====================================================

    public List<LLResultTypes.FiducialResult> getTagInfo() {
        return detectedTags;
    }
}
