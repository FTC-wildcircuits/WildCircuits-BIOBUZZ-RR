package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.Gamepad;

public class Subsystem_TeleControls {

    private final Subsystem_Intake intakeSubsystem;
    private final Subsystem_Launcher launcherSubsystem;
    private final Subsystem_Shooter shooterSubsystem;

    public Subsystem_TeleControls(Subsystem_Intake intake, Subsystem_Launcher launcher, Subsystem_Shooter shooter) {
        this.intakeSubsystem = intake;
        this.launcherSubsystem = launcher;
        this.shooterSubsystem = shooter;
    }

    /**
     * Handles all driver and operator gamepad bindings for auxiliary mechanisms during TeleOp.
     */
    public void handleTeleOpControls(Gamepad gamepad1, Gamepad gamepad2) {
        // --- Launcher Control (Driver 2 D-Pad) ---
        if (gamepad2.dpad_up) {
            launcherSubsystem.setPower(launcherSubsystem.LAUNCHER_IN_POWER);
        } else if (gamepad2.dpad_down) {
            launcherSubsystem.setPower(launcherSubsystem.LAUNCHER_REVERSE_POWER);
        } else if (gamepad2.dpad_right) {
            launcherSubsystem.setPower(launcherSubsystem.LAUNCHER_REST_POWER);
        }

        // --- Intake Control (Driver 1 Bumpers) ---
        if (gamepad1.right_bumper) {
            intakeSubsystem.setPower(intakeSubsystem.INTAKE_IN_POWER);
        } else if (gamepad1.left_bumper) {
            intakeSubsystem.setPower(intakeSubsystem.INTAKE_REST_POWER);
        }
    }
}