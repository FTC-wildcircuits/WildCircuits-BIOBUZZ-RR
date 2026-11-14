package org.firstinspires.ftc.teamcode.mechanisms;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Collections;
import java.util.List;

public class AprilTagWebcam {
    public static final int FIRST_HIVE_ID = 30;
    public static final int LAST_HIVE_ID = 45;

    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private List<AprilTagDetection> detectedTags = Collections.emptyList();
    private Telemetry telemetry;
    private String cameraStatus = "Webcam unavailable";

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam == null) {
            List<WebcamName> webcams = hardwareMap.getAll(WebcamName.class);
            if (webcams.size() != 1) {
                cameraStatus = "Configure the Logitech as Webcam 1";
                return;
            }
            webcam = webcams.get(0);
        }

        // SDK 11 treats the BIOBUZZ cluster members as individual tags.
        AprilTagLibrary.Builder tags = new AprilTagLibrary.Builder()
                .addTags(AprilTagGameDatabase.getCurrentGameTagLibrary());
        for (int id = FIRST_HIVE_ID; id <= LAST_HIVE_ID; id++) {
            tags.addTag(id, "BIOBUZZ Hive " + id, 3.25, DistanceUnit.INCH);
        }

        try {
            aprilTagProcessor = new AprilTagProcessor.Builder()
                    .setTagLibrary(tags.build())
                    .setDrawTagID(true)
                    .setDrawTagOutline(true)
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(640, 480))
                    .addProcessor(aprilTagProcessor)
                    .build();
            cameraStatus = "Opening webcam";
        } catch (RuntimeException e) {
            cameraStatus = "Webcam setup failed: " + e.getMessage();
        }
    }

    public void update() {
        if (visionPortal == null) {
            return;
        }
        VisionPortal.CameraState state = visionPortal.getCameraState();
        cameraStatus = state.toString();
        detectedTags = state == VisionPortal.CameraState.STREAMING
                ? aprilTagProcessor.getDetections() : Collections.emptyList();
    }

    public String getCameraStatus() {
        return cameraStatus;
    }

    public boolean isStreaming() {
        return visionPortal != null && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    public List<AprilTagDetection> getDetectedTags() {
        return detectedTags;
    }

    public AprilTagDetection getTagBySpecificId(int id) {
        for (AprilTagDetection detection : detectedTags) {
            if (detection.id == id) {
                return detection;
            }
        }
        return null;
    }

    public void displayDetectionTelemetry(AprilTagDetection detection) {
        if (detection == null) {
            return;
        }
        if (detection.ftcPose == null) {
            telemetry.addData("Tag " + detection.id, "ID only | center %.0f, %.0f px",
                    detection.center.x, detection.center.y);
            return;
        }
        telemetry.addData("Tag " + detection.id,
                "right %+.1f | forward %.1f | up %+.1f in | yaw %+.1f | roll %+.1f deg",
                detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z,
                detection.ftcPose.yaw, detection.ftcPose.roll);
    }

    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
        detectedTags = Collections.emptyList();
    }
}
