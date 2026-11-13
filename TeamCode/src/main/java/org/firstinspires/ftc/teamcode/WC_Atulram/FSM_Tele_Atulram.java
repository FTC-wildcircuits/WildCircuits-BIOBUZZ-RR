package org.firstinspires.ftc.teamcode.WC_Atulram;

import android.util.Size;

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
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Collections;
import java.util.List;

@Config
@TeleOp(name = "WC Atul - AprilTag Aim")
public class FSM_Tele_Atulram extends OpMode {

    private MecanumDrive mecanumDrive;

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


    // Declare OpMode members and variables
    ElapsedTime runtime = new ElapsedTime();

    DcMotor lf_drive;
    DcMotor rf_drive;
    DcMotor lb_drive;
    DcMotor rb_drive;

    DcMotor Shooter = null;
    DcMotor Intake = null;

//    CRServo GrabberL = null;
//    CRServo GrabberR = null;

    CRServo Launcher = null;
    ElapsedTime launchtimer = new ElapsedTime();

    // IMU robotImu = null;

    HuskyLens camera = null;

    private LiftState CurrentState;
    private boolean stopWasPressed;
    private boolean shootWasPressed;
    private boolean assistedShot;
    private boolean aimWasPressed;
    private boolean shotRequestedAfterAim;
    private boolean aimOwnsFlywheel;
    private double powerBeforeAim;
    private final ElapsedTime flywheelTimer = new ElapsedTime();
    private final ElapsedTime hiveShotTimer = new ElapsedTime();


    // Servo Variables

    public final double MIN_POSITION = 0.0;
    public final double MAX_POSITION = 1.0;
    public double positionAdjustment = 0.01;
    //    public double GRABBERL_IN_POWER = 1.0;
//    public double GRABBERR_IN_POWER = 1.0;
//    public double GRABBERL_REST_POWER = 0.0;
//    public double GRABBERR_REST_POWER = 0.0;
//    public double GRABBERL_REVERSE_POWER = -1.0;
//    public double GRABBERR_REVERSE_POWER = -1.0;
    public double LAUNCHER_IN_POWER = 1.0;
    public double LAUNCHER_REST_POWER = 0.0;
    public double LAUNCHER_REVERSE_POWER = -1.0;
    public boolean launchtimerstarted = false;

    // Timer Variables
    public double launchDuration = 10.0;
    //public int CRGrabberTimer = 120;
    public int CRLauncherTimer = 120;
    public int IntakeMotorTimer = 120;
    public int ShooterMotorTimer = 120;
    double launcherclip;
    public double servoPosition = 0.0;

    // Motor Variablesn
    public static double SHOOTER_SHOOT_POWER = 0.55;
    public double SHOOTER_REST_POWER = 0.0;
    public double SHOOTER_REVERSE_POWER = -0.55;
    public double INTAKE_IN_POWER = 1.0;
    public double INTAKE_SHOOT_POWER = 1.0;
    public double INTAKE_REST_POWER = 0.0;
    public double INTAKE_REVERSE_POWER = -1.0;
    public double DRIVEMOTOR_POWER_ZERO = 0.0;
    double shooterclip;
    // double v

    // Wait Variables
    public static double action_wait = 0.1;
    public static double pause = 0.7;

    // Camera and reverse settings, tunable in FTC Dashboard.
    public static double AIM_TARGET_X_PX = 160;
    public static double AIM_TURN_DIRECTION = 1; // Use -1 if the camera image X is reversed.
    public static double AIM_CAMERA_HFOV_DEG = 60;
    public static int AIM_GOAL_HUSKY_ID = -1;    // Any tag until a learned HuskyLens ID is selected.
    public static int AIM_GOAL_C920_ID = -1;     // Set the printed goal tag ID to select it.
    public static double AIM_C920_TARGET_BEARING_DEG = 0;
    public static double AIM_MIN_TURN = 0.15;
    public static double AIM_MAX_TURN = 0.32;
    public static double BACKUP_DISTANCE_IN = 12;
    public static double BACKUP_POWER = 0.63;
    public static int BACKUP_DIRECTION = 1; // Road Runner X direction away from the goal on this robot.
    public static double BACKUP_RIGHT_DEG = 3.4; // Right of the direction of travel. Zero is straight.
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
        OFF, ARMED, TURN, SETTLE, BACKUP, DONE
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
    private String aimStatus = "tap gamepad1 D-pad up to arm";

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

        Pose2d InitialPose = new Pose2d(0, 0, 0);     // Beginning pose

        mecanumDrive = new MecanumDrive(hardwareMap, InitialPose);

        runtime.reset();

        // Initialize the hardware map - Motors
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

        Shooter = hardwareMap.get(DcMotor.class, "Shooter");
        Shooter.setDirection(DcMotor.Direction.FORWARD);
        //Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Intake.setDirection(DcMotor.Direction.FORWARD);
        //Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize the hardware map - Servos
//        GrabberL = hardwareMap.get(CRServo.class, "GrabberL");
//        GrabberL.setDirection(CRServo.Direction.FORWARD);
//
//        GrabberR = hardwareMap.get(CRServo.class, "GrabberR");
//        GrabberR.setDirection(CRServo.Direction.REVERSE);

        Launcher = hardwareMap.get(CRServo.class, "Launcher");
        Launcher.setDirection(CRServo.Direction.REVERSE);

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
        }
        stopWasPressed = stopPressed;

        boolean shootPressed = gamepad2.right_bumper || gamepad1.y;
        boolean shootRequested = shootPressed && !shootWasPressed;
        shootWasPressed = shootPressed;

        boolean aimPressed = gamepad1.dpad_up || gamepad1.right_bumper;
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
        // The latched move runs without I2C calls or additional frames.
        if (CurrentState != LiftState.Stop && (aimPhase == AimPhase.OFF
                || aimPhase == AimPhase.ARMED || aimPhase == AimPhase.DONE)) {
            pollCamera();
        }
        updateAim(currentPose, armPressed, stopMechanismsPressed);
        if (CurrentState != LiftState.Stop) {
            move();
        }

        telemetry.addData("State", CurrentState);
        telemetry.addData("Position", currentPose.position);
        telemetry.addData("Shooter Power", Shooter.getPower());
        telemetry.addData("Intake Power", Intake.getPower());
        telemetry.addData("Launcher Power", Launcher.getPower());
        addGamepadTelemetry();
        addVisionTelemetry();

        switch (CurrentState) {
            case RegTele:
                if (stopMechanismsPressed) {
                    break;
                }
                TeleOperations();
                //Other States
                if (gamepad2.x) {
                    CurrentState = LiftState.Intake;
                } else if (gamepad2.y) {
                    CurrentState = LiftState.OutTake;
                } else if (shootRequested) {
                    assistedShot = aimPhase != AimPhase.OFF;
                    shotRequestedAfterAim = aimPhase == AimPhase.DONE;
                    if (!assistedShot) {
                        Shooter.setPower(Range.clip(SHOOTER_SHOOT_POWER, 0, 1));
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

            case Intake:
                Shooter.setPower(SHOOTER_REST_POWER);
                Launcher.setPower(LAUNCHER_REST_POWER);
                Actions.runBlocking(new ParallelAction(
//                        new CRServo_Action_Continuous(GrabberR, GRABBERR_IN_POWER),
//                        new CRServo_Action_Continuous(GrabberL, GRABBERL_IN_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER)

                ));
                CurrentState = LiftState.RegTele;
                break;

            case OutTake:
                Actions.runBlocking(new ParallelAction(
//                        new CRServo_Action_Continuous(GrabberR, GRABBERR_REVERSE_POWER),
//                        new CRServo_Action_Continuous(GrabberL, GRABBERL_REVERSE_POWER),
                        new MotorActionContinuous(Intake, INTAKE_REVERSE_POWER)
                ));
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
                Launcher.setPower(Range.clip(LAUNCHER_IN_POWER, 0, 1));
                Intake.setPower(INTAKE_SHOOT_POWER);
                if (assistedShot) {
                    aimOwnsFlywheel = false;
                    aimPhase = AimPhase.OFF;
                    aimStatus = "shot fed - tap D-pad up to aim again";
                }
                CurrentState = LiftState.RegTele;
                break;

            case Transfer:
//                GrabberR.setPower(GRABBERR_REST_POWER);
//                GrabberL.setPower(GRABBERL_REST_POWER);
                Actions.runBlocking(new ParallelAction(
                        new CRServo_Action_Continuous(Launcher, LAUNCHER_IN_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER),
                        new MotorActionContinuous(Shooter, SHOOTER_SHOOT_POWER)
                ));
                /*Intake.setPower(INTAKE_REST_POWER);
                Launcher.setPower(LAUNCHER_REST_POWER);*/
                CurrentState = LiftState.RegTele;
                break;

            case RTransfer:
//                GrabberR.setPower(GRABBERR_REST_POWER);
//                GrabberL.setPower(GRABBERL_REST_POWER);
                Actions.runBlocking(new SequentialAction(
                        new CRServo_Action_Continuous(Launcher, LAUNCHER_REVERSE_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER),
                        new MotorActionContinuous(Shooter, SHOOTER_SHOOT_POWER)
                ));
               /* Intake.setPower(INTAKE_REST_POWER);
                Launcher.setPower(LAUNCHER_REST_POWER);*/
                CurrentState = LiftState.RegTele;
                break;

            // Emergency Stop Button Just in case
            case Stop:
                lf_drive.setPower(DRIVEMOTOR_POWER_ZERO);
                rf_drive.setPower(DRIVEMOTOR_POWER_ZERO);
                lb_drive.setPower(DRIVEMOTOR_POWER_ZERO);
                rb_drive.setPower(DRIVEMOTOR_POWER_ZERO);

                stopMechanisms();
                break;

            // Only Pressed at the Start of Teleop
            case Begin:
                Actions.runBlocking(new ParallelAction(
//                        new CRServo_Action_Continuous(GrabberR, GRABBERR_IN_POWER),
//                        new CRServo_Action_Continuous(GrabberL, GRABBERL_IN_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER)
                ));
               /* Intake.setPower(INTAKE_REST_POWER);
                GrabberR.setPower(GRABBERR_REST_POWER);
                GrabberL.setPower(GRABBERL_REST_POWER);*/
                CurrentState = LiftState.RegTele;
        }
        telemetry.update();
    }

    private void stopMechanisms() {
        Shooter.setPower(SHOOTER_REST_POWER);
        Intake.setPower(INTAKE_REST_POWER);
        Launcher.setPower(LAUNCHER_REST_POWER);
    }

    // The stick keeps the normal Road Runner X mapping. D-pad down moves away from the goal.
    public void move() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        if (gamepad1.left_bumper) {
            // Steering fallback for controllers that don't report the right-stick X axis.
            turn = strafe;
            strafe = 0;
        }
        if (aimHasControl) {
            forward = aimForward;
            strafe = aimStrafe;
            turn = aimTurn;
        } else if (gamepad1.dpad_down && !gamepad1.dpad_up && !driverOverride()) {
            forward = Math.copySign(MANUAL_BACKUP_POWER, BACKUP_DIRECTION);
            strafe = 0;
            turn = 0;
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

        if (CurrentState == LiftState.Stop || stopMechanismsPressed || gamepad1.dpad_down || driverOverride()) {
            if (aimPhase != AimPhase.OFF) {
                cancelAim("aim canceled by driver");
            }
            return;
        }
        if (armPressed) {
            if (aimPhase != AimPhase.OFF) {
                cancelAim("aim canceled - tap D-pad up to arm again");
                return;
            }
            if ((camera == null && visionPortal == null) || CurrentState == LiftState.HiveShoot) {
                aimStatus = CurrentState == LiftState.HiveShoot ? "finish the shot before arming" : "camera unavailable";
                return;
            }
            aimPhase = AimPhase.ARMED;
            aimTimer.reset();
            aimStatus = "armed - waiting for one tag sighting";
        }
        if (aimPhase == AimPhase.OFF) {
            return;
        }
        // Direct mechanism commands take precedence over automatic spin-up.
        if (gamepad2.x || gamepad2.y || gamepad2.b || gamepad2.left_bumper || gamepad2.start
                || gamepad2.dpad_up || gamepad2.dpad_down || gamepad2.dpad_right) {
            cancelAim("manual mechanism control");
            return;
        }

        aimHasControl = true;
        switch (aimPhase) {
            case ARMED:
                AimTarget target = cameraFrameTimer.seconds() <= CAMERA_MAX_AGE_S ? pickGoalTag() : null;
                if (target != null) {
                    latchTag(target, pose);
                } else if (aimTimer.seconds() >= ARM_TIMEOUT_S) {
                    cancelAim("no tag seen - tap D-pad up to retry");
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
                    cancelAim("shot window expired - tap D-pad up to arm again");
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

        powerBeforeAim = Shooter.getPower();
        aimOwnsFlywheel = true;
        Intake.setPower(INTAKE_REST_POWER);
        Launcher.setPower(LAUNCHER_REST_POWER);
        Shooter.setPower(Range.clip(SHOOTER_SHOOT_POWER, 0, 1));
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

        // Use the timer only for the portion of the move where odometry stopped advancing.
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
        gamepad1.rumble(250);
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
            Shooter.setPower(powerBeforeAim);
            aimOwnsFlywheel = false;
        }
        aimPhase = AimPhase.OFF;
        aimHasControl = false;
        aimStatus = reason;
    }

    // Basic Teleop Functions
    public void TeleOperations() {
        if (gamepad2.dpad_up) {
            Launcher.setPower(LAUNCHER_IN_POWER);        // keeps spinning one way
        } else if (gamepad2.dpad_down) {
            Launcher.setPower(LAUNCHER_REVERSE_POWER);   // keeps spinning the other way
        } else if (gamepad2.dpad_right) {
            Launcher.setPower(LAUNCHER_REST_POWER);      // stop it
        }

        //Intake Motor and Grabber control
       /* if (gamepad1.right_bumper) {
            Intake.setPower(INTAKE_IN_POWER);
            GrabberL.setPower(GRABBERL_IN_POWER);
            GrabberR.setPower(GRABBERR_IN_POWER);
        } else if (gamepad1.left_bumper) {
            Intake.setPower(INTAKE_REST_POWER);
            GrabberL.setPower(GRABBERL_REST_POWER);
            GrabberR.setPower(GRABBERR_REST_POWER);
        }*/
        //Shooter Motor control
      /*  double shooterPower = -gamepad2.left_stick_y;
        shooterclip = Range.clip(shooterPower, -SHOOTER_SHOOT_POWER, SHOOTER_SHOOT_POWER);
        Shooter.setPower(shooterclip);*/

        //Emergency Stop Button (create one for all non-drive motors and servos)
      /*  if (gamepad1.x) {
            Shooter.setPower(SHOOTER_REST_POWER);
            Intake.setPower(INTAKE_REST_POWER);
            Launcher.setPower(LAUNCHER_REST_POWER);
            GrabberL.setPower(GRABBERL_REST_POWER);
            GrabberR.setPower(GRABBERR_REST_POWER);
        }*/
        //Time bound CRServo for Launcher

      /*  if (!launchtimerstarted && gamepad1.a) {
            Launcher.setPower(LAUNCHER_IN_POWER);
            launchtimer.reset();
            launchtimerstarted = true;
        }
        if (launchtimerstarted && (launchtimer.seconds() >= launchDuration)) {
            Launcher.setPower(LAUNCHER_IN_POWER);
            launchtimerstarted = false;
        }

        if (gamepad1.b) {
            Launcher.setPower(LAUNCHER_REST_POWER);
        }
        if (gamepad1.a) {
            Launcher.setPower(LAUNCHER_IN_POWER);
        } else if (gamepad1.b) {
            Launcher.setPower(LAUNCHER_REVERSE_POWER);
        } else {
            Launcher.setPower(LAUNCHER_REST_POWER);
        }*/

    }

    // Servo action build for roadrunner to use
    public static class ServoAction implements Action {
        Servo servo;
        double position;
        ElapsedTime timer = null;

        public ServoAction(Servo srv, double pos) {
            this.servo = srv;
            this.position = pos;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (timer == null) {
                timer = new ElapsedTime();
                servo.setPosition(position);
            }

            return timer.seconds() < action_wait;
        }
    }

    // Double Motor Action build for roadrunner to use
    public static class DoubleMotorAction implements Action {
        DcMotor motor1;
        DcMotor motor2;
        double position_tgt1;
        double position_tgt2;
        double power1;
        double power2;
        ElapsedTime timer = null;

        public DoubleMotorAction(DcMotor mot1, DcMotor mot2, double pos1, double pos2, double pow1, double pow2) {
            this.motor1 = mot1;
            this.position_tgt1 = pos1;
            this.power1 = pow1;
            this.motor2 = mot2;
            this.position_tgt2 = -pos2;
            this.power2 = pow2;
        }

        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (motor1.getCurrentPosition() < position_tgt1) {
                timer = new ElapsedTime();
                motor1.setPower(power1);
                motor2.setPower(power2);
                motor1.setTargetPosition((int) (position_tgt1));
                // motor2.setTargetPosition((int) (position_tgt2));
                motor1.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
            return timer.seconds() < action_wait;
        }
    }

    // Double Servo action build for roadrunner to use
    public static class DoubleServoAction implements Action {
        Servo servo1;
        double position1;
        Servo servo2;
        double position2;
        ElapsedTime timer = null;

        public DoubleServoAction(Servo srv1, Servo srv2, double pos1, double pos2) {
            this.servo1 = srv1;
            this.servo2 = srv2;
            this.position1 = pos1;
            this.position2 = pos2;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (timer == null) {
                timer = new ElapsedTime();
                servo1.setPosition(position1);
                servo2.setPosition(position2);
            }

            return timer.seconds() < action_wait;
        }
    }

    // Motor Action-2 build for roadrunner to use
    public static class MotorAction2 implements Action {
        DcMotor motor;
        double position_tgt;
        double power;

        public MotorAction2(DcMotor mot, double pos, double pow) {
            this.motor = mot;
            this.position_tgt = pos;
            this.power = pow;
        }

        public boolean run(@NonNull TelemetryPacket telemetryPacket) {

            if (motor.getCurrentPosition() != position_tgt) {
                motor.setPower(power);
                motor.setTargetPosition((int) (position_tgt));
                motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                return true;
            } else {
                motor.setPower(0);
                return false;
            }
        }
    }

    // Motor Action-Time build for roadrunner to use
    public static class MotorActionTimeBase implements Action {
        DcMotor motor;
        double time;
        double power;
        ElapsedTime timer = null;

        public MotorActionTimeBase(DcMotor mot, double sec, double pow) {
            this.motor = mot;
            this.time = sec;
            this.power = pow;
        }

        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (timer.seconds() < time) {
                timer = new ElapsedTime();
                motor.setPower(power);
                return true;
            } else {
                motor.setPower(0);
                return false;
            }
        }
    }

    // CRServo Action build for roadrunner to use
    public class CRServo_Action implements Action {
        CRServo crServo;
        double power;
        int seconds;
        ElapsedTime timer = null;

        public CRServo_Action(CRServo c, double p, int s) {
            this.crServo = c;
            this.seconds = s;
            this.power = p;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (timer.seconds() < seconds) {
                timer = new ElapsedTime();
                crServo.setPower(power);
            }
            return false;
        }
    }

    // Continuous Motor Action build for roadrunner to use (Non-timed)
    public static class MotorActionContinuous implements Action {
        DcMotor motor;
        double power;
        boolean initialized = false;

        public MotorActionContinuous(DcMotor mot, double pow) {
            this.motor = mot;
            this.power = pow;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (!initialized) {
                motor.setPower(power);
                initialized = true;
            }
            // Return false immediately so RoadRunner moves to the next instruction
            // while the motor continues running in the background.
            return false;
        }
    }

    // CRServo Action build for roadrunner to use (Continuous / Non-timed)
    public static class CRServo_Action_Continuous implements Action {
        CRServo crServo;
        double power;
        boolean initialized = false;

        public CRServo_Action_Continuous(CRServo c, double p) {
            this.crServo = c;
            this.power = p;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (!initialized) {
                crServo.setPower(power);
                initialized = true;
            }
            // Return false immediately so RoadRunner moves on to the next action
            // while the servo keeps running continuously in the hardware background.
            return false;
        }
    }
}
