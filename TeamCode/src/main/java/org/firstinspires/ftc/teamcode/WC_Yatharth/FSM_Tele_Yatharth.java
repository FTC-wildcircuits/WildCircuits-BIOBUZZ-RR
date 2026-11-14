package org.firstinspires.ftc.teamcode.WC_Yatharth;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_Launcher;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Subsystem_TeleControls;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Collections;
import java.util.List;

@Config
//@TeleOp(name = "WC Atul - AprilTag Aim")
public class FSM_Tele_Yatharth extends OpMode {

    private MecanumDrive mecanumDrive;

    // Declare Subsystems
    private Subsystem_Intake intakeSubsystem;
    private Subsystem_Launcher launcherSubsystem;
    private Subsystem_Shooter shooterSubsystem;
    private Subsystem_TeleControls teleControls;

    public enum LiftState {
        RegTele,
        Intake,
        OutTake,
        Transfer,
        RTransfer,
        HiveShoot,
        DriveToPoint,
        Stop,
        Begin
    }

    // Declare OpMode members and variables
    ElapsedTime runtime = new ElapsedTime();

    DcMotor lf_drive;
    DcMotor rf_drive;
    DcMotor lb_drive;
    DcMotor rb_drive;

    ElapsedTime launchtimer = new ElapsedTime();

    HuskyLens camera = null;

    private LiftState CurrentState;
    private boolean stopWasPressed;
    private boolean shootWasPressed;
    private boolean dpadUpWasPressed;
    private boolean dpadDownWasPressed;
    private boolean assistedShot;
    private boolean aimWasPressed;
    private boolean shotRequestedAfterAim;
    private boolean aimOwnsFlywheel;
    private double powerBeforeAim;
    private final ElapsedTime flywheelTimer = new ElapsedTime();
    private final ElapsedTime hiveShotTimer = new ElapsedTime();

    // Road Runner point-to-point action storage
    private Action driveAction = null;

    // Configurable Coordinate Targets (Tunable in FTC Dashboard)
    public static double TARGET_X = -122.9;
    public static double TARGET_Y = 9.8;
    public static double TARGET_HEADING = 0.99; // radians

    public static double HOME_X = -6.0;
    public static double HOME_Y = 0.0;
    public static double HOME_HEADING = 0.0; // radians

    // Servo Variables
    public final double MIN_POSITION = 0.0;
    public final double MAX_POSITION = 1.0;
    public double positionAdjustment = 0.01;
    public boolean launchtimerstarted = false;

    // Timer Variables
    public double launchDuration = 10.0;
    public int CRLauncherTimer = 120;
    public int IntakeMotorTimer = 120;
    public int ShooterMotorTimer = 120;
    double launcherclip;
    public double servoPosition = 0.0;

    // Motor Variables
    public double DRIVEMOTOR_POWER_ZERO = 0.0;
    double shooterclip;

    // Wait Variables
    public static double action_wait = 0.1;
    public static double pause = 0.7;

    // Camera and reverse settings, tunable in FTC Dashboard.
    public static double AIM_TARGET_X_PX = 160;
    public static double AIM_TURN_DIRECTION = 1;
    public static double AIM_CAMERA_HFOV_DEG = 60;
    public static int AIM_GOAL_HUSKY_ID = -1;
    public static int AIM_GOAL_C920_ID = -1;
    public static double AIM_C920_TARGET_BEARING_DEG = 0;
    public static double AIM_MIN_TURN = 0.15;
    public static double AIM_MAX_TURN = 0.32;
    public static double BACKUP_DISTANCE_IN = 12;
    public static double BACKUP_POWER = 0.63;
    public static int BACKUP_DIRECTION = 1;
    public static double BACKUP_RIGHT_DEG = 3.4;
    public static double BACKUP_FALLBACK_IN_PER_SEC = 18;

    private static final double CAMERA_READ_PERIOD_S = 0.08;
    private static final double CAMERA_MAX_AGE_S = 0.25;
    private static final double ARM_TIMEOUT_S = 4.0;
    private static final double TURN_TIMEOUT_S = 1.35;
    private static final double TURN_SETTLE_S = 0.12;
    private static final double TURN_TOLERANCE_RAD = Math.toRadians(2.5);
    private static final double MAX_TURN_RAD = Math.toRadians(32);
    private static final double MAX_BACKUP_TIME_S = 7;
    private static final double BACKUP_STALL_TIME_S = 0.60;
    private static final double BACKUP_PROGRESS_STEP_IN = 0.75;
    private static final double BACKUP_SLOW_ZONE_IN = 10;
    private static final double STICK_OVERRIDE = 0.18;
    private static final double MANUAL_BACKUP_POWER = 0.30;
    private static final double FLYWHEEL_SPINUP_S = 1.0;
    private static final double SHOT_TIMEOUT_S = 14;
    private static final double READY_TIMEOUT_S = 12;
    private static final HuskyLens.Block[] NO_TAGS = new HuskyLens.Block[0];

    private enum AimPhase {
        OFF,
        ARMED,
        TURN,
        SETTLE,
        BACKUP,
        DONE
    }

    private AimPhase aimPhase = AimPhase.OFF;
    private final ElapsedTime cameraTimer = new ElapsedTime();
    private final ElapsedTime cameraFrameTimer = new ElapsedTime();
    private final ElapsedTime aimTimer = new ElapsedTime();
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private List<AprilTagDetection> webcamTags = Collections.emptyList();
    private HuskyLens.Block[] visibleTags = NO_TAGS;
    private AimTarget aimTag;
    private Pose2d backupStart;
    private double turnTargetHeading;
    private double initialTurn;
    private double backupTarget;
    private double backupDirection;
    private double backupAngle;
    private double backupProgress;
    private double lastBackupProgress;
    private double lastBackupProgressTime;
    private double aimForward;
    private double aimStrafe;
    private double aimTurn;
    private boolean turnLimited;
    private boolean shotNeedsConfirmation;
    private boolean aimHasControl;
    private String cameraStatus = "not initialized";
    private String aimStatus = "gamepad aim controls disabled";

    private static final class AimTarget {
        final int id;
        final double turnRadians;

        AimTarget(int id, double turnRadians) {
            this.id = id;
            this.turnRadians = turnRadians;
        }
    }

    @Override
    public void init() {
        Pose2d InitialPose = new Pose2d(0, 0, 0);

        mecanumDrive = new MecanumDrive(hardwareMap, InitialPose);

        // Initialize Subsystems
        intakeSubsystem = new Subsystem_Intake(hardwareMap);
        launcherSubsystem = new Subsystem_Launcher(hardwareMap);
        shooterSubsystem = new Subsystem_Shooter(hardwareMap);
        teleControls = new Subsystem_TeleControls(intakeSubsystem, launcherSubsystem, shooterSubsystem);

        runtime.reset();

        lf_drive = hardwareMap.get(DcMotor.class, "leftFront");
        lf_drive.setDirection(DcMotor.Direction.REVERSE);
        lf_drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        rf_drive = hardwareMap.get(DcMotor.class, "rightFront");
        rf_drive.setDirection(DcMotor.Direction.FORWARD);
        rf_drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        lb_drive = hardwareMap.get(DcMotor.class, "leftBack");
        lb_drive.setDirection(DcMotor.Direction.REVERSE);
        lb_drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        rb_drive = hardwareMap.get(DcMotor.class, "rightBack");
        rb_drive.setDirection(DcMotor.Direction.FORWARD);
        rb_drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        initializeCamera();
        addVisionTelemetry();

        telemetry.update();

        CurrentState = LiftState.RegTele;
    }

    @Override
    public void init_loop() {
        addGamepadTelemetry();
        pollCamera();
        addVisionTelemetry();
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean stopPressed = gamepad2.dpad_left;
        if (stopPressed && !stopWasPressed) {
            CurrentState = CurrentState == LiftState.Stop ? LiftState.RegTele : LiftState.Stop;
            driveAction = null;
        }
        stopWasPressed = stopPressed;

        boolean shootPressed = gamepad2.right_bumper;
        boolean shootRequested = shootPressed && !shootWasPressed;
        shootWasPressed = shootPressed;

        boolean dpadUpPressed = gamepad1.dpad_up;
        boolean dpadUpRequested = dpadUpPressed && !dpadUpWasPressed;
        dpadUpWasPressed = dpadUpPressed;

        boolean dpadDownPressed = gamepad1.dpad_down;
        boolean dpadDownRequested = dpadDownPressed && !dpadDownWasPressed;
        dpadDownWasPressed = dpadDownPressed;

        boolean aimPressed = false;
        boolean armPressed = aimPressed && !aimWasPressed;
        aimWasPressed = aimPressed;

        boolean stopMechanismsPressed = gamepad1.a || gamepad2.a;
        if (stopMechanismsPressed && CurrentState != LiftState.Stop) {
            if (aimPhase != AimPhase.OFF) {
                cancelAim("mechanisms stopped");
            }
            stopMechanisms();
            CurrentState = LiftState.RegTele;
        }

        mecanumDrive.updatePoseEstimate();
        Pose2d currentPose = mecanumDrive.localizer.getPose();

        if (CurrentState != LiftState.Stop && (aimPhase == AimPhase.OFF
                || aimPhase == AimPhase.ARMED || aimPhase == AimPhase.DONE)) {
            pollCamera();
        }
        updateAim(currentPose, armPressed, stopMechanismsPressed);

        if (CurrentState == LiftState.DriveToPoint && driverOverride()) {
            driveAction = null;
            CurrentState = LiftState.RegTele;
        }

        if (CurrentState != LiftState.Stop && CurrentState != LiftState.DriveToPoint) {
            move();
        }

        telemetry.addData("State", CurrentState);
        telemetry.addData("Position", currentPose.position);
        telemetry.addData("Heading (rad)", "%.2f", currentPose.heading.toDouble());
        telemetry.addData("Shooter Power", shooterSubsystem.getPower());
        telemetry.addData("Intake Power", intakeSubsystem.getPower());
        telemetry.addData("Launcher Power", launcherSubsystem.getPower());
        addGamepadTelemetry();
        addVisionTelemetry();

        switch (CurrentState) {
            case RegTele:
                if (stopMechanismsPressed) {
                    break;
                }
                teleControls.handleTeleOpControls(gamepad1, gamepad2);

                if (dpadUpRequested) {
                    driveAction = mecanumDrive.actionBuilder(currentPose)
                            .strafeToLinearHeading(new Vector2d(TARGET_X, TARGET_Y), TARGET_HEADING)
                            .build();
                    CurrentState = LiftState.DriveToPoint;
                } else if (dpadDownRequested) {
                    driveAction = mecanumDrive.actionBuilder(currentPose)
                            .strafeToLinearHeading(new Vector2d(HOME_X, HOME_Y), HOME_HEADING)
                            .build();
                    CurrentState = LiftState.DriveToPoint;
                } else if (gamepad2.x) {
                    CurrentState = LiftState.Intake;
                } else if (gamepad2.y) {
                    CurrentState = LiftState.OutTake;
                } else if (shootRequested) {
                    assistedShot = aimPhase != AimPhase.OFF;
                    shotRequestedAfterAim = aimPhase == AimPhase.DONE;
                    if (!assistedShot) {
                        shooterSubsystem.setPower(Range.clip(shooterSubsystem.SHOOTER_SHOOT_POWER, 0, 1));
                        flywheelTimer.reset();
                    }
                    hiveShotTimer.reset();
                    CurrentState = LiftState.HiveShoot;
                } else if (gamepad2.b) {
                    CurrentState = LiftState.Transfer;
                } else if (gamepad2.left_bumper) {
                    CurrentState = LiftState.RTransfer;
                } else if (gamepad2.start) {
                    CurrentState = LiftState.Begin;
                }
                break;

            case DriveToPoint:
                if (dpadUpRequested) {
                    driveAction = mecanumDrive.actionBuilder(currentPose)
                            .strafeToLinearHeading(new Vector2d(TARGET_X, TARGET_Y), TARGET_HEADING)
                            .build();
                } else if (dpadDownRequested) {
                    driveAction = mecanumDrive.actionBuilder(currentPose)
                            .strafeToLinearHeading(new Vector2d(HOME_X, HOME_Y), HOME_HEADING)
                            .build();
                }

                if (driveAction != null) {
                    boolean actionStillRunning = driveAction.run(new TelemetryPacket());
                    if (!actionStillRunning) {
                        driveAction = null;
                        CurrentState = LiftState.RegTele;
                    }
                } else {
                    CurrentState = LiftState.RegTele;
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
                if (assistedShot && (aimPhase == AimPhase.OFF || hiveShotTimer.seconds() >= SHOT_TIMEOUT_S)) {
                    telemetry.addData("Shot", "canceled");
                    CurrentState = LiftState.RegTele;
                    break;
                }
                if ((assistedShot && aimPhase != AimPhase.DONE) || flywheelTimer.seconds() < FLYWHEEL_SPINUP_S) {
                    telemetry.addData("Shot", "queued");
                    break;
                }
                if (assistedShot && shotNeedsConfirmation && !shotRequestedAfterAim) {
                    telemetry.addData("Shot", "check aim and range, then press shoot again");
                    CurrentState = LiftState.RegTele;
                    break;
                }
                Actions.runBlocking(new ParallelAction(
                        new Subsystem_Launcher.Launcher_Feed(launcherSubsystem),
                        new Subsystem_Intake.Intake_Shoot(intakeSubsystem)
                ));
                shooterSubsystem.setPower(shooterSubsystem.SHOOTER_REST_POWER);
                if (assistedShot) {
                    aimOwnsFlywheel = false;
                    aimPhase = AimPhase.OFF;
                    aimStatus = "shot fed";
                }
                CurrentState = LiftState.RegTele;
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
                lf_drive.setPower(DRIVEMOTOR_POWER_ZERO);
                rf_drive.setPower(DRIVEMOTOR_POWER_ZERO);
                lb_drive.setPower(DRIVEMOTOR_POWER_ZERO);
                rb_drive.setPower(DRIVEMOTOR_POWER_ZERO);

                stopMechanisms();
                break;

            case Begin:
                Actions.runBlocking(new Subsystem_Intake.Intake_Forward(intakeSubsystem));
                CurrentState = LiftState.RegTele;
        }
        telemetry.update();
    }

    private void stopMechanisms() {
        shooterSubsystem.setPower(shooterSubsystem.SHOOTER_REST_POWER);
        intakeSubsystem.setPower(intakeSubsystem.INTAKE_REST_POWER);
        launcherSubsystem.setPower(launcherSubsystem.LAUNCHER_REST_POWER);
    }

    public void move() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        if (gamepad1.left_bumper) {
            turn = strafe;
            strafe = 0;
        }
        if (aimHasControl) {
            forward = aimForward;
            strafe = aimStrafe;
            turn = aimTurn;
        }
        mecanumDrive.setDrivePowers(new PoseVelocity2d(new Vector2d(forward, strafe), turn));
    }

    private boolean driverOverride() {
        return Math.abs(gamepad1.right_stick_x) > STICK_OVERRIDE
                || Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > STICK_OVERRIDE;
    }

    private void addGamepadTelemetry() {
        telemetry.addData("Xbox left X/Y", "%+.2f / %+.2f", gamepad1.left_stick_x, gamepad1.left_stick_y);
        telemetry.addData("Xbox right X/Y", "%+.2f / %+.2f", gamepad1.right_stick_x, gamepad1.right_stick_y);
        telemetry.addData("Xbox LT/RT", "%.2f / %.2f", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Xbox D-pad U/D/L/R", "%b / %b / %b / %b",
                gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);
        telemetry.addData("Xbox LB/RB", "%b / %b", gamepad1.left_bumper, gamepad1.right_bumper);
    }

    private void initializeCamera() {
        try {
            WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
            if (webcam != null) {
                aprilTagProcessor = new AprilTagProcessor.Builder()
                        .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                        .build();
                visionPortal = new VisionPortal.Builder()
                        .setCamera(webcam)
                        .setCameraResolution(new Size(640, 480))
                        .addProcessor(aprilTagProcessor)
                        .build();
                cameraStatus = "Webcam 1 / opening";
                return;
            }

            camera = hardwareMap.tryGet(HuskyLens.class, "huskylens");
            if (camera == null) {
                List<HuskyLens> cameras = hardwareMap.getAll(HuskyLens.class);
                if (cameras.size() == 1) {
                    camera = cameras.get(0);
                }
            }
            if (camera == null) {
                cameraStatus = "configure Webcam 1 or the I2C HuskyLens";
            } else if (!camera.knock()) {
                camera = null;
                cameraStatus = "no I2C reply - check cable and HuskyLens I2C mode";
            } else {
                camera.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
                cameraStatus = "connected / Tag Recognition";
            }
        } catch (RuntimeException e) {
            camera = null;
            cameraStatus = "camera setup error: " + e.getClass().getSimpleName();
        }
    }

    private void pollCamera() {
        if ((camera == null && visionPortal == null) || cameraTimer.seconds() < CAMERA_READ_PERIOD_S) {
            return;
        }
        cameraTimer.reset();
        if (visionPortal != null) {
            VisionPortal.CameraState state = visionPortal.getCameraState();
            cameraStatus = "Webcam 1 / " + state;
            if (state == VisionPortal.CameraState.STREAMING) {
                List<AprilTagDetection> freshTags = aprilTagProcessor.getFreshDetections();
                if (freshTags != null) {
                    webcamTags = freshTags;
                    cameraFrameTimer.reset();
                }
            } else {
                webcamTags = Collections.emptyList();
            }
            return;
        }
        try {
            HuskyLens.Block[] blocks = camera.blocks();
            visibleTags = blocks == null ? NO_TAGS : blocks;
            cameraStatus = visibleTags.length == 0 ? "connected / no tags" : "connected / tags visible";
        } catch (RuntimeException e) {
            visibleTags = NO_TAGS;
            cameraStatus = "I2C read error: " + e.getClass().getSimpleName();
        }
        cameraFrameTimer.reset();
    }

    @Override
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    private void addVisionTelemetry() {
        boolean cameraPaused = aimPhase == AimPhase.TURN
                || aimPhase == AimPhase.SETTLE || aimPhase == AimPhase.BACKUP;
        telemetry.addData("Camera", cameraPaused ? "using latched tag" : cameraStatus);
        boolean fresh = cameraPaused || cameraFrameTimer.seconds() <= CAMERA_MAX_AGE_S;
        if (visionPortal != null) {
            telemetry.addData("Tags seen", fresh ? webcamTags.size() : 0);
            if (fresh) {
                for (AprilTagDetection tag : webcamTags) {
                    if (tag.ftcPose != null) {
                        telemetry.addData("AprilTag " + tag.id, "bearing %+.1f deg | range %.1f in",
                                tag.ftcPose.bearing, tag.ftcPose.range);
                    } else {
                        telemetry.addData("AprilTag " + tag.id, "no pose in SDK tag library");
                    }
                }
            }
        } else {
            telemetry.addData(cameraPaused ? "Tags at lock" : "Tags seen", visibleTags.length);
            for (HuskyLens.Block tag : visibleTags) {
                telemetry.addData("Husky ID " + tag.id, "x=%d y=%d | %dx%d px",
                        tag.x, tag.y, tag.width, tag.height);
            }
        }
        telemetry.addData("Aim", aimStatus);
        if (aimTag != null && aimPhase != AimPhase.OFF) {
            telemetry.addData("Locked tag", "ID %d | turn %+.1f deg", aimTag.id, Math.toDegrees(initialTurn));
            telemetry.addData("Reverse (in)", "%.1f / %.1f", backupProgress, backupTarget);
            if (aimPhase == AimPhase.BACKUP) {
                telemetry.addData("Reverse power / time", "%.2f / %.1f s", Math.hypot(aimForward, aimStrafe), aimTimer.seconds());
            }
        }
    }

    private void updateAim(Pose2d pose, boolean armPressed, boolean stopMechanismsPressed) {
        aimHasControl = false;
        aimForward = 0;
        aimStrafe = 0;
        aimTurn = 0;

        if (CurrentState == LiftState.Stop || stopMechanismsPressed || driverOverride()) {
            if (aimPhase != AimPhase.OFF) {
                cancelAim("aim canceled by driver");
            }
            return;
        }

        if (aimPhase == AimPhase.OFF) {
            return;
        }

        aimHasControl = true;
        switch (aimPhase) {
            case ARMED:
                AimTarget target = cameraFrameTimer.seconds() <= CAMERA_MAX_AGE_S ? pickGoalTag() : null;
                if (target != null) {
                    latchTag(target, pose);
                } else if (aimTimer.seconds() >= ARM_TIMEOUT_S) {
                    cancelAim("no tag seen");
                }
                break;

            case TURN:
                double error = wrapAngle(turnTargetHeading - pose.heading.toDouble());
                if (!Double.isFinite(error) || Math.abs(error) <= TURN_TOLERANCE_RAD
                        || error * initialTurn <= 0 || Math.abs(error) > Math.abs(initialTurn) + Math.toRadians(6)
                        || aimTimer.seconds() >= TURN_TIMEOUT_S) {
                    turnLimited = !Double.isFinite(error) || Math.abs(error) > TURN_TOLERANCE_RAD;
                    aimPhase = AimPhase.SETTLE;
                    aimTimer.reset();
                    aimStatus = turnLimited ? "turn ended early - preparing to back up" : "centered - preparing to back up";
                } else {
                    double power = Range.clip(0.8 * Math.abs(error), AIM_MIN_TURN, AIM_MAX_TURN);
                    aimTurn = Math.copySign(power, initialTurn);
                }
                break;

            case SETTLE:
                if (aimTimer.seconds() >= TURN_SETTLE_S) {
                    backupStart = pose;
                    lastBackupProgress = 0;
                    lastBackupProgressTime = 0;
                    aimPhase = AimPhase.BACKUP;
                    aimTimer.reset();
                    aimStatus = "backing straight";
                    updateBackup(pose);
                }
                break;

            case BACKUP:
                updateBackup(pose);
                break;

            case DONE:
                if (aimTimer.seconds() >= READY_TIMEOUT_S) {
                    cancelAim("shot window expired");
                }
                break;
        }
    }

    private void latchTag(AimTarget tag, Pose2d pose) {
        aimTag = tag;
        backupTarget = Range.clip(BACKUP_DISTANCE_IN, 12, 72);
        backupDirection = Math.copySign(1, BACKUP_DIRECTION);
        backupAngle = Math.toRadians(Range.clip(BACKUP_RIGHT_DEG, -15, 15));
        backupProgress = 0;

        initialTurn = Range.clip(tag.turnRadians, -MAX_TURN_RAD, MAX_TURN_RAD);
        turnTargetHeading = pose.heading.toDouble() + initialTurn;
        turnLimited = false;

        powerBeforeAim = shooterSubsystem.getPower();
        aimOwnsFlywheel = true;
        intakeSubsystem.setPower(intakeSubsystem.INTAKE_REST_POWER);
        launcherSubsystem.setPower(launcherSubsystem.LAUNCHER_REST_POWER);
        shooterSubsystem.setPower(Range.clip(shooterSubsystem.SHOOTER_SHOOT_POWER, 0, 1));
        flywheelTimer.reset();
        aimTimer.reset();

        if (Math.abs(initialTurn) <= TURN_TOLERANCE_RAD) {
            aimPhase = AimPhase.SETTLE;
            aimStatus = "tag locked - flywheel on";
        } else {
            aimPhase = AimPhase.TURN;
            aimStatus = "tag locked - turning once, flywheel on";
        }
    }

    private void updateBackup(Pose2d pose) {
        double heading = backupStart.heading.toDouble() - backupAngle;
        double dx = pose.position.x - backupStart.position.x;
        double dy = pose.position.y - backupStart.position.y;
        backupProgress = backupDirection * (dx * Math.cos(heading) + dy * Math.sin(heading));
        double elapsed = aimTimer.seconds();
        if (Double.isFinite(backupProgress) && backupProgress >= lastBackupProgress + BACKUP_PROGRESS_STEP_IN) {
            lastBackupProgress = backupProgress;
            lastBackupProgressTime = elapsed;
        }

        double stalledFor = elapsed - lastBackupProgressTime;
        double estimatedProgress = lastBackupProgress
                + stalledFor * Range.clip(BACKUP_FALLBACK_IN_PER_SEC, 8, 30);
        if (elapsed >= 0.15 && Double.isFinite(backupProgress) && backupProgress >= backupTarget) {
            finishAim(false);
        } else if (elapsed >= MAX_BACKUP_TIME_S
                || (stalledFor >= BACKUP_STALL_TIME_S && estimatedProgress >= backupTarget)) {
            finishAim(true);
        } else {
            double power = Range.clip(BACKUP_POWER, 0.25, 0.65);
            double remainingFraction = Range.clip((backupTarget - lastBackupProgress) / BACKUP_SLOW_ZONE_IN, 0, 1);
            double signedPower = backupDirection * Math.max(0.25, power * remainingFraction);
            aimForward = signedPower * Math.cos(backupAngle);
            aimStrafe = -signedPower * Math.sin(backupAngle);
        }
    }

    private void finishAim(boolean timedBackup) {
        aimPhase = AimPhase.DONE;
        aimTimer.reset();
        shotNeedsConfirmation = turnLimited || timedBackup;
        if (turnLimited) {
            aimStatus = "backup finished - check aim before shooting";
        } else if (timedBackup) {
            aimStatus = "reverse ended on timer - check distance";
        } else {
            aimStatus = "positioned - press gamepad2 right bumper";
        }
    }

    private static double wrapAngle(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private AimTarget pickGoalTag() {
        if (visionPortal != null) {
            AprilTagDetection best = null;
            double bestError = Double.POSITIVE_INFINITY;
            for (AprilTagDetection tag : webcamTags) {
                if (tag.ftcPose == null || (AIM_GOAL_C920_ID >= 0 && tag.id != AIM_GOAL_C920_ID)) {
                    continue;
                }
                double error = Math.abs(tag.ftcPose.bearing - AIM_C920_TARGET_BEARING_DEG);
                if (error < bestError) {
                    best = tag;
                    bestError = error;
                }
            }
            if (best == null) {
                return null;
            }
            double turn = AIM_TURN_DIRECTION * (best.ftcPose.bearing - AIM_C920_TARGET_BEARING_DEG);
            return new AimTarget(best.id, Math.toRadians(turn));
        }

        HuskyLens.Block best = null;
        double bestScore = Double.POSITIVE_INFINITY;
        for (HuskyLens.Block tag : visibleTags) {
            if (tag.width < 4 || tag.height < 4 || tag.x < 0 || tag.x >= 320
                    || (AIM_GOAL_HUSKY_ID >= 0 && tag.id != AIM_GOAL_HUSKY_ID)) {
                continue;
            }
            double score = Math.abs(tag.x - AIM_TARGET_X_PX) - 0.20 * tag.height;
            if (score < bestScore) {
                best = tag;
                bestScore = score;
            }
        }
        if (best == null) {
            return null;
        }
        double halfFov = Math.toRadians(Range.clip(AIM_CAMERA_HFOV_DEG, 30, 110)) / 2;
        double focalLength = 160 / Math.tan(halfFov);
        double tagBearing = Math.atan2(best.x - 160, focalLength);
        double targetBearing = Math.atan2(AIM_TARGET_X_PX - 160, focalLength);
        return new AimTarget(best.id, -AIM_TURN_DIRECTION * (tagBearing - targetBearing));
    }

    private void cancelAim(String reason) {
        if (aimOwnsFlywheel) {
            shooterSubsystem.setPower(powerBeforeAim);
            aimOwnsFlywheel = false;
        }
        aimPhase = AimPhase.OFF;
        aimHasControl = false;
        aimStatus = reason;
    }
}