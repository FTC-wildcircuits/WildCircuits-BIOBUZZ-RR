package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.AprilTagWebcam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "AprilTag Webcam Test", group = "Diagnostics")
public class AprilTagWebcamABHI extends OpMode {
    private final AprilTagWebcam webcam = new AprilTagWebcam();

    @Override
    public void init() {
        webcam.init(hardwareMap, telemetry);
    }

    @Override
    public void init_loop() {
        loop();
    }

    @Override
    public void loop() {
        webcam.update();
        telemetry.addData("Webcam", webcam.getCameraStatus());
        telemetry.addData("Tags seen", webcam.getDetectedTags().size());
        for (AprilTagDetection tag : webcam.getDetectedTags()) {
            webcam.displayDetectionTelemetry(tag);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        webcam.stop();
    }
}
