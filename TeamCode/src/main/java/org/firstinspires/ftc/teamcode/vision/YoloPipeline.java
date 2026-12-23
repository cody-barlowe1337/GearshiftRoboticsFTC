package org.firstinspires.ftc.teamcode.vision;

import android.content.Context;
import android.content.res.AssetFileDescriptor;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;
import org.tensorflow.lite.DataType;
import org.tensorflow.lite.Interpreter;

import java.io.FileInputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.MappedByteBuffer;
import java.nio.channels.FileChannel;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public class YoloPipeline extends OpenCvPipeline {

    private static final String MODEL_FILENAME = "best.tflite";
    private static final float CONFIDENCE_THRESHOLD = 0.50f;

    // MUST match the order of "names" in your dataset's data.yaml
    private static final String[] LABELS =
            {"blue", "blue nectar", "pollen", "red", "red nectar", "yellow"};

    public static class Detection {
        public final String label;
        public final float confidence;
        public final Rect box;

        Detection(String label, float confidence, Rect box) {
            this.label = label;
            this.confidence = confidence;
            this.box = box;
        }
    }

    private Interpreter tflite;
    private boolean channelsFirst;
    private int size;
    private ByteBuffer inputBuffer;
    private float[] inputValues;
    private byte[] pixels;
    private float[][][] output;

    private final Mat rgb = new Mat();
    private final Mat resized = new Mat();
    private final Mat boxed = new Mat();

    private volatile List<Detection> detections = Collections.emptyList();
    private volatile String status = "Loading";
    private volatile long inferenceMs;

    public YoloPipeline(Context context) {
        try {
            Interpreter.Options options = new Interpreter.Options();
            options.setNumThreads(4);
            tflite = new Interpreter(loadModel(context), options);

            int[] in = tflite.getInputTensor(0).shape();
            int[] out = tflite.getOutputTensor(0).shape();
            if (tflite.getInputTensor(0).dataType() != DataType.FLOAT32
                    || out.length != 3 || out[1] != 4 + LABELS.length) {
                status = "Unsupported model: need float32 input and [1,10,N] output";
                tflite.close();
                tflite = null;
                return;
            }

            channelsFirst = in[1] == 3;          // [1,3,H,W] vs [1,H,W,3]
            size = channelsFirst ? in[2] : in[1]; // 320, 640, etc. read from the model
            inputBuffer = ByteBuffer.allocateDirect(4 * 3 * size * size)
                    .order(ByteOrder.nativeOrder());
            inputValues = new float[3 * size * size];
            pixels = new byte[3 * size * size];
            output = new float[out[0]][out[1]][out[2]];
            status = "OK, input size " + size + (channelsFirst ? " NCHW" : " NHWC");
        } catch (Exception e) {
            status = "Model load failed: " + e.getMessage();
            tflite = null;
        }
    }

    private static MappedByteBuffer loadModel(Context context) throws IOException {
        try (AssetFileDescriptor fd = context.getAssets().openFd(MODEL_FILENAME);
             FileInputStream stream = new FileInputStream(fd.getFileDescriptor())) {
            return stream.getChannel().map(FileChannel.MapMode.READ_ONLY,
                    fd.getStartOffset(), fd.getDeclaredLength());
        }
    }

    @Override
    public Mat processFrame(Mat input) {
        if (tflite == null) return input;

        // Letterbox: keep the aspect ratio and pad with gray
        float scale = Math.min(size / (float) input.cols(), size / (float) input.rows());
        int newW = Math.round(input.cols() * scale);
        int newH = Math.round(input.rows() * scale);
        int padX = (size - newW) / 2;
        int padY = (size - newH) / 2;

        Imgproc.cvtColor(input, rgb, Imgproc.COLOR_RGBA2RGB);
        Imgproc.resize(rgb, resized, new Size(newW, newH));
        Core.copyMakeBorder(resized, boxed, padY, size - newH - padY, padX, size - newW - padX,
                Core.BORDER_CONSTANT, new Scalar(114, 114, 114));
        boxed.get(0, 0, pixels);

        int area = size * size;
        for (int i = 0; i < area; i++) {
            for (int c = 0; c < 3; c++) {
                int index = channelsFirst ? c * area + i : i * 3 + c;
                inputValues[index] = (pixels[i * 3 + c] & 0xFF) / 255f;
            }
        }
        inputBuffer.rewind();
        FloatBuffer floats = inputBuffer.asFloatBuffer();
        floats.put(inputValues);

        long start = System.currentTimeMillis();
        tflite.run(inputBuffer, output);
        inferenceMs = System.currentTimeMillis() - start;

        // YOLOv8 output is [1][4 + classes][N]: cx, cy, w, h, then one score per class
        float[][] out = output[0];
        List<Detection> candidates = new ArrayList<>();
        for (int i = 0; i < out[0].length; i++) {
            int id = 0;
            for (int c = 1; c < LABELS.length; c++) {
                if (out[4 + c][i] > out[4 + id][i]) id = c;
            }
            float score = out[4 + id][i];
            if (score < CONFIDENCE_THRESHOLD) continue;

            // Boxes may be 0-1 or input pixels depending on the export
            float unit = (out[2][i] <= 2f && out[3][i] <= 2f) ? size : 1f;
            float cx = out[0][i] * unit, cy = out[1][i] * unit;
            float w = out[2][i] * unit, h = out[3][i] * unit;

            int x1 = clamp((cx - w / 2 - padX) / scale, input.cols());
            int y1 = clamp((cy - h / 2 - padY) / scale, input.rows());
            int x2 = clamp((cx + w / 2 - padX) / scale, input.cols());
            int y2 = clamp((cy + h / 2 - padY) / scale, input.rows());

            candidates.add(new Detection(LABELS[id], score, new Rect(x1, y1, x2 - x1, y2 - y1)));
        }

        // Non-maximum suppression: keep only the best box for each ball
        Collections.sort(candidates, (p, q) -> Float.compare(q.confidence, p.confidence));
        List<Detection> found = new ArrayList<>();
        Scalar green = new Scalar(0, 255, 0, 255);
        for (Detection det : candidates) {
            boolean duplicate = false;
            for (Detection kept : found) {
                if (iou(det.box, kept.box) > 0.5) {
                    duplicate = true;
                    break;
                }
            }
            if (duplicate) continue;
            found.add(det);
            Imgproc.rectangle(input, det.box.tl(), det.box.br(), green, 2);
            Imgproc.putText(input, det.label, new Point(det.box.x, Math.max(15, det.box.y - 5)),
                    Imgproc.FONT_HERSHEY_SIMPLEX, 0.6, green, 2);
        }
        detections = found;
        return input;
    }

    private static double iou(Rect a, Rect b) {
        double w = Math.max(0, Math.min(a.x + a.width, b.x + b.width) - Math.max(a.x, b.x));
        double h = Math.max(0, Math.min(a.y + a.height, b.y + b.height) - Math.max(a.y, b.y));
        double overlap = w * h;
        double union = a.area() + b.area() - overlap;
        return union > 0 ? overlap / union : 0;
    }

    private static int clamp(float value, int max) {
        return Math.max(0, Math.min(Math.round(value), max - 1));
    }

    public List<Detection> getLatestDetections() { return detections; }
    public String getStatus() { return status; }
    public long getInferenceMs() { return inferenceMs; }
}