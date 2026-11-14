package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.AprilTagWebcam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "AprilTag Webcam Test", group = "Diagnostics")
public class AprilTagWebcamABHI extends OpMode {
    private final AprilTagWebcam webcam = new AprilTagWebcam();

    AprilTagWebcam aprilTagWebcam1 = new AprilTagWebcam();

    @Override
    public void init() {
    }

    @Override
    public void loop() {
    }
}
