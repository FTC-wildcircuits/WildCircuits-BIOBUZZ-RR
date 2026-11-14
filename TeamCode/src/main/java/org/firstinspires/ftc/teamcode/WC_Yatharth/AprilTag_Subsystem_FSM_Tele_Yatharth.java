package org.firstinspires.ftc.teamcode.WC_Yatharth;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_AprilTags;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_Launcher;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_TeleControls;

@Config
@TeleOp(name = "AAA_FSM Roadrunner Teleop_Yatharth")
public class AprilTag_Subsystem_FSM_Tele_Yatharth extends OpMode {

    // Declare Subsystems
    private Subsystem_Drive driveSubsystem;
    private Subsystem_Intake intakeSubsystem;
    private Subsystem_Launcher launcherSubsystem;
    private Subsystem_Shooter shooterSubsystem;
    private Subsystem_AprilTags aprilTagsSubsystem;
    private Subsystem_TeleControls teleControls;

    public enum LiftState {
        RegTele,
        Intake,
        OutTake,
        Transfer,
        RTransfer,
        HiveShoot,
        Stop,
        Begin
    }

    ElapsedTime runtime = new ElapsedTime();

    private LiftState CurrentState;
    private boolean stopWasPressed;
    private boolean shootWasPressed;
    private boolean assistedShot;
    private boolean shooterSpinningUp;
    private double powerBeforeShot;
    private final ElapsedTime hiveShotTimer = new ElapsedTime();

    // Rising-edge state tracking booleans for gamepad inputs
    private boolean intakeWasPressed;
    private boolean outtakeWasPressed;
    private boolean transferWasPressed;
    private boolean rTransferWasPressed;

    public static double action_wait = 0.1;
    public static double pause = 0.7;
    public static double AIM_SHOOT_WAIT_S = 5.0;

    @Override
    public void init() {
        Pose2d initialPose = new Pose2d(0, 0, 0);

        // Initialize Subsystems
        driveSubsystem = new Subsystem_Drive(hardwareMap, initialPose);
        intakeSubsystem = new Subsystem_Intake(hardwareMap);
        launcherSubsystem = new Subsystem_Launcher(hardwareMap);
        shooterSubsystem = new Subsystem_Shooter(hardwareMap);
        aprilTagsSubsystem = new Subsystem_AprilTags(hardwareMap);
        teleControls = new Subsystem_TeleControls(intakeSubsystem, launcherSubsystem, shooterSubsystem);

        runtime.reset();

        telemetry.addData("Vision Status", aprilTagsSubsystem.getVisionStatus());
        telemetry.update();

        CurrentState = LiftState.RegTele;
    }

    @Override
    public void loop() {
        boolean stopPressed = gamepad2.dpad_left;
        if (stopPressed && !stopWasPressed) {
            CurrentState = CurrentState == LiftState.Stop ? LiftState.RegTele : LiftState.Stop;
            shooterSpinningUp = false;
        }
        stopWasPressed = stopPressed;

        boolean shootPressed = gamepad2.right_bumper;
        boolean shootRequested = shootPressed && !shootWasPressed;
        shootWasPressed = shootPressed;

        // Rising-edge button checks
        boolean intakePressed = gamepad2.x;
        boolean intakeRequested = intakePressed && !intakeWasPressed;
        intakeWasPressed = intakePressed;

        boolean outtakePressed = gamepad2.y;
        boolean outtakeRequested = outtakePressed && !outtakeWasPressed;
        outtakeWasPressed = outtakePressed;

        boolean transferPressed = gamepad2.b;
        boolean transferRequested = transferPressed && !transferWasPressed;
        transferWasPressed = transferPressed;

        boolean rTransferPressed = gamepad2.left_bumper;
        boolean rTransferRequested = rTransferPressed && !rTransferWasPressed;
        rTransferWasPressed = rTransferPressed;

        MecanumDrive mecanumDrive = driveSubsystem.getMecanumDrive();
        PoseVelocity2d velocity = mecanumDrive.updatePoseEstimate();
        Pose2d currentPose = mecanumDrive.localizer.getPose();

        aprilTagsSubsystem.updateAim(currentPose, velocity, gamepad1, CurrentState == LiftState.Stop);

        if (CurrentState != LiftState.Stop) {
            driveSubsystem.move(gamepad1, aprilTagsSubsystem);
        }

        telemetry.addData("State", CurrentState);
        telemetry.addData("Position", currentPose.position);
        telemetry.addData("Heading", currentPose.heading);
        telemetry.addData("Shooter Power", shooterSubsystem.getPower());
        telemetry.addData("Intake Power", intakeSubsystem.getPower());
        telemetry.addData("Aim Status", aprilTagsSubsystem.getVisionStatus());

        if (gamepad1.right_bumper) {
            telemetry.addData("Aim error (px)", "%.1f", aprilTagsSubsystem.getAimErrorPx());
            telemetry.addData("Tags seen / in cluster", aprilTagsSubsystem.getAimTagsSeen() + " / " + aprilTagsSubsystem.getAimTagCount());
            telemetry.addData("Backup (in)", "%.1f / %.1f", aprilTagsSubsystem.getBackupDistance(), Subsystem_AprilTags.AIM_BACKUP_IN);
        }

        switch (CurrentState) {
            case RegTele:
                teleControls.handleTeleOpControls(gamepad1, gamepad2);
                if (intakeRequested) {
                    CurrentState = LiftState.Intake;
                } else if (outtakeRequested) {
                    CurrentState = LiftState.OutTake;
                } else if (shootRequested) {
                    assistedShot = gamepad1.right_bumper;
                    shooterSpinningUp = false;
                    hiveShotTimer.reset();
                    CurrentState = LiftState.HiveShoot;
                     if (gamepad2.right_bumper) {
                         CurrentState = LiftState.HiveShoot;
                     }
                } else if (transferRequested) {
                    CurrentState = LiftState.Transfer;
                } else if (gamepad2.a) {
                    CurrentState = LiftState.RTransfer;
                } else if (rTransferRequested) {
                    CurrentState = LiftState.RTransfer;
                } else if (gamepad2.b) {
                    CurrentState = LiftState.RTransfer;
                } else if (gamepad2.start) {
                    CurrentState = LiftState.Begin;
                }
                break;

            case Intake:
                shooterSubsystem.setPower(shooterSubsystem.SHOOTER_REST_POWER);
                launcherSubsystem.setPower(launcherSubsystem.LAUNCHER_REST_POWER);
                Actions.runBlocking(new Subsystem_Intake.Intake_Forward(intakeSubsystem));
                CurrentState = LiftState.RegTele;
                break;

            case OutTake:
                Actions.runBlocking(new Subsystem_Intake.Intake_Reverse(intakeSubsystem));
                CurrentState = LiftState.RegTele;
                break;

            case HiveShoot:
                if (assistedShot && (!gamepad1.right_bumper || !aprilTagsSubsystem.isConnected()
                        || aprilTagsSubsystem.getAimPhase() == Subsystem_AprilTags.AimPhase.ABORTED
                        || (shooterSpinningUp && aprilTagsSubsystem.getAimPhase() != Subsystem_AprilTags.AimPhase.READY))) {
                    if (shooterSpinningUp) {
                        shooterSubsystem.setPower(powerBeforeShot);
                    }
                    telemetry.addData("Shot", "canceled - aim was interrupted");
                    CurrentState = LiftState.RegTele;
                    break;
                }

                if (assistedShot && aprilTagsSubsystem.getAimPhase() != Subsystem_AprilTags.AimPhase.READY) {
                    if (hiveShotTimer.seconds() >= AIM_SHOOT_WAIT_S) {
                        telemetry.addData("Shot", "canceled - aim timed out");
                        CurrentState = LiftState.RegTele;
                    }
                    break;
                }

                if (!shooterSpinningUp) {
                    powerBeforeShot = shooterSubsystem.getPower();
                    shooterSubsystem.setPower(shooterSubsystem.SHOOTER_SHOOT_POWER);
                    hiveShotTimer.reset();
                    shooterSpinningUp = true;
                } else if (hiveShotTimer.seconds() >= 1.0) {
                    Actions.runBlocking(new ParallelAction(
                            new Subsystem_Launcher.Launcher_Feed(launcherSubsystem),
                            new Subsystem_Intake.Intake_Shoot(intakeSubsystem)
                    ));
                    // Reset shooter power and state cleanly before going back to RegTele
                    shooterSubsystem.setPower(shooterSubsystem.SHOOTER_REST_POWER);
                    shooterSpinningUp = false;
                    CurrentState = LiftState.RegTele;
                }
                break;

            case Transfer:
                Actions.runBlocking(new ParallelAction(
                        new Subsystem_Launcher.Launcher_Feed(launcherSubsystem),
                        new Subsystem_Intake.Intake_Forward(intakeSubsystem),
                        new Subsystem_Shooter.Shoot_Forward(shooterSubsystem)
                ));
                CurrentState = LiftState.RegTele;
                break;

            case RTransfer:
                Actions.runBlocking(new SequentialAction(
                        new Subsystem_Launcher.Launcher_Reverse(launcherSubsystem),
                        new Subsystem_Intake.Intake_Forward(intakeSubsystem),
                        new Subsystem_Shooter.Shoot_Forward(shooterSubsystem)
                ));
                CurrentState = LiftState.RegTele;
                break;

            case Stop:
                driveSubsystem.stop();
                Actions.runBlocking(new ParallelAction(
                        new Subsystem_Shooter.Shooter_Stop(shooterSubsystem),
                        new Subsystem_Intake.Intake_Stop(intakeSubsystem),
                        new Subsystem_Launcher.Launcher_Stop(launcherSubsystem)
                ));
                break;

            case Begin:
                Actions.runBlocking(new Subsystem_Intake.Intake_Forward(intakeSubsystem));
                CurrentState = LiftState.RegTele;
        }
        telemetry.update();
    }
}