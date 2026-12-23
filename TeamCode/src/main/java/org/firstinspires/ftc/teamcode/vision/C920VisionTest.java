package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvWebcam;

@TeleOp(name = "C920 YOLO Vision Test", group = "Vision")
public class C920VisionTest extends LinearOpMode {

    private volatile String cameraStatus = "Opening";

    @Override
    public void runOpMode() {
        int viewId = hardwareMap.appContext.getResources().getIdentifier(
                "cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        final OpenCvWebcam webcam = OpenCvCameraFactory.getInstance()
                .createWebcam(hardwareMap.get(WebcamName.class, "Webcam 1"), viewId);

        YoloPipeline pipeline = new YoloPipeline(hardwareMap.appContext);
        webcam.setPipeline(pipeline);

        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam.startStreaming(640, 480, OpenCvCameraRotation.UPRIGHT);
                cameraStatus = "Streaming";
            }

            @Override
            public void onError(int errorCode) {
                cameraStatus = "Error " + errorCode;
            }
        });

        while (!isStarted() && !isStopRequested()) {
            report(pipeline);
            sleep(50);
        }

        while (opModeIsActive()) {
            report(pipeline);
            sleep(50);
        }

        webcam.closeCameraDevice();
    }

    private void report(YoloPipeline pipeline) {
        telemetry.addData("Camera", cameraStatus);
        telemetry.addData("Model", pipeline.getStatus());
        telemetry.addData("Inference", "%d ms", pipeline.getInferenceMs());

        java.util.List<YoloPipeline.Detection> balls = pipeline.getLatestDetections();
        telemetry.addData("Balls", balls.size());
        for (YoloPipeline.Detection ball : balls) {
            telemetry.addLine(String.format("%s %.0f%% at X=%d, Y=%d",
                    ball.label, ball.confidence * 100,
                    ball.box.x + ball.box.width / 2,
                    ball.box.y + ball.box.height / 2));
        }
        telemetry.update();
    }
}