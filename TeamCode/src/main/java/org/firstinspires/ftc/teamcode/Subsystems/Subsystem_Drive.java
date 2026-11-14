package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.MecanumDrive;

public class Subsystem_Drive {

    private final MecanumDrive mecanumDrive;

    public Subsystem_Drive(HardwareMap hardwareMap, Pose2d initialPose) {
        this.mecanumDrive = new MecanumDrive(hardwareMap, initialPose);
    }

    public MecanumDrive getMecanumDrive() {
        return mecanumDrive;
    }

    /**
     * Handles robot movement, automatically switching between manual stick control
     * and automated AprilTag alignment when aiming is active.
     */
    public void move(Gamepad gamepad1, Subsystem_AprilTags aprilTagsSubsystem) {
        if (aprilTagsSubsystem.getAimPhase() != Subsystem_AprilTags.AimPhase.SEARCHING
                && aprilTagsSubsystem.getAimPhase() != Subsystem_AprilTags.AimPhase.ABORTED) {
            // Automated AprilTag alignment movement
            mecanumDrive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(aprilTagsSubsystem.getAimForward(), 0),
                    aprilTagsSubsystem.getAimTurn()
            ));
        } else {
            // Manual driver stick control
            mecanumDrive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                    -gamepad1.right_stick_x
            ));
        }
    }

    /**
     * Stops the drivetrain completely for emergency stops or end-of-match.
     */
    public void stop() {
        mecanumDrive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
    }
}