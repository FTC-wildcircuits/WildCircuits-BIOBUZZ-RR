package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.mechanisms.AprilTagWebcam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public class AprilTagWebcamABHI extends OpMode {

    AprilTagWebcam aprilTagWebcam1 = new AprilTagWebcam();

    @Override
    public void init() {
        aprilTagWebcam1.init(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        aprilTagWebcam1.update();
        AprilTagDetection id20= aprilTagWebcam1.getTagBySpecificId(20);
        aprilTagWebcam1.displayDetectionTelemetry(id20);
    }
}
