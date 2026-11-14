package org.firstinspires.ftc.teamcode.WC_Aabheer;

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

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Arrays;

@Config
//@TeleOp(name = "AAA_FSM Roadrunner Teleop_Atul")
public class AbhiBESTtele extends OpMode {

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
    private boolean shooterSpinningUp;
    private double powerBeforeShot;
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
    public double SHOOTER_SHOOT_POWER = 0.55;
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

    // HuskyLens aiming settings, tunable in FTC Dashboard.
    private static final int HUSKY_WIDTH_PX = 320;
    private static final int AIM_SETTLE_READS = 3;
    private static final double AIM_SETTLE_SPIN = 0.20;  // rad/s
    private static final double AIM_SETTLE_SPEED = 2.0;  // in/s

    public static double AIM_DIRECTION = 1.0;  // Set to -1 if aiming turns away from the tag.
    public static double AIM_TARGET_PX = 160;   // Camera column that lines up the shooter.
    public static double AIM_KP = 0.004;
    public static double AIM_KD = 0.06;
    public static double AIM_MIN_TURN = 0.065;
    public static double AIM_MAX_TURN = 0.23;
    public static double AIM_TOLERANCE_PX = 10;
    public static double AIM_REAIM_PX = 16;
    public static double AIM_LOOK_PERIOD_S = 0.10;
    public static double AIM_STICK_OVERRIDE = 0.20;
    public static double AIM_CENTER_TIMEOUT_S = 3.0;
    public static double AIM_SHOOT_WAIT_S = 5.0;
    public static int AIM_CLUSTER_GAP_PX = 45;
    public static int AIM_MIN_ID = 0;
    public static int AIM_MAX_ID = Integer.MAX_VALUE;

    public static double AIM_BACKUP_IN = 4.0;
    public static double AIM_BACKUP_POWER = 0.18;
    public static double AIM_BACKUP_TIMEOUT_S = 1.25;

    private enum AimPhase {
        SEARCHING,
        CENTERING,
        BACKING_UP,
        VERIFYING,
        READY,
        ABORTED
    }

    private AimPhase aimPhase = AimPhase.SEARCHING;
    private final ElapsedTime aimLookTimer = new ElapsedTime();
    private final ElapsedTime aimPhaseTimer = new ElapsedTime();
    private Pose2d backupStart;
    private double backupDistance;
    private double aimForward;
    private double aimTurn;
    private double aimColumn = Double.NaN;
    private double aimErrorPx = Double.NaN;
    private boolean insideAimDeadband;
    private int centeredReads;
    private int aimTagsSeen;
    private int aimTagCount;
    private String aimStatus = "off";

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

        try {
            camera = hardwareMap.get(HuskyLens.class, "huskylens");
            if (camera.knock()) {
                camera.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
                telemetry.addData("HuskyLens", "connected");
            } else {
                camera = null;
                telemetry.addData("HuskyLens", "no response - check wiring and I2C mode");
            }
        } catch (RuntimeException e) {
            camera = null;
            telemetry.addData("HuskyLens", "check the I2C device named huskylens");
        }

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

        PoseVelocity2d velocity = mecanumDrive.updatePoseEstimate();
        Pose2d currentPose = mecanumDrive.localizer.getPose();
        updateAim(currentPose, velocity);
        if (CurrentState != LiftState.Stop) {
            move();
        }

        telemetry.addData("State", CurrentState);
        telemetry.addData("Position", currentPose.position);
        telemetry.addData("Heading", currentPose.heading);
        telemetry.addData("Shooter Power", Shooter.getPower());
        telemetry.addData("Intake Power", Intake.getPower());
        telemetry.addData("Launcher Power", Launcher.getPower());
        telemetry.addData("Aim", aimStatus);
        if (gamepad1.right_bumper) {
            telemetry.addData("Aim error (px)", "%.1f", aimErrorPx);
            telemetry.addData("Tags seen / in cluster", aimTagsSeen + " / " + aimTagCount);
            telemetry.addData("Backup (in)", "%.1f / %.1f", backupDistance, AIM_BACKUP_IN);
        }

        switch (CurrentState) {
            case RegTele:
                // On Gamepad 1 if Needed
                TeleOperations();
                //Other States
                if (gamepad2.x) {
                    CurrentState = LiftState.Intake;
                } else if (gamepad2.y) {
                    CurrentState = LiftState.OutTake;
                } else if (shootRequested) {
                    assistedShot = gamepad1.right_bumper;
                    shooterSpinningUp = false;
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
                if (assistedShot && (!gamepad1.right_bumper || camera == null
                        || aimPhase == AimPhase.ABORTED
                        || (shooterSpinningUp && aimPhase != AimPhase.READY))) {
                    if (shooterSpinningUp) {
                        Shooter.setPower(powerBeforeShot);
                    }
                    telemetry.addData("Shot", "canceled - aim was interrupted");
                    CurrentState = LiftState.RegTele;
                    break;
                }

                if (assistedShot && aimPhase != AimPhase.READY) {
                    if (hiveShotTimer.seconds() >= AIM_SHOOT_WAIT_S) {
                        telemetry.addData("Shot", "canceled - aim timed out");
                        CurrentState = LiftState.RegTele;
                    }
                    break;
                }

                // Keep the one-second shooter spin-up while TeleOp keeps running.
                if (!shooterSpinningUp) {
                    powerBeforeShot = Shooter.getPower();
                    Shooter.setPower(SHOOTER_SHOOT_POWER);
                    hiveShotTimer.reset();
                    shooterSpinningUp = true;
                } else if (hiveShotTimer.seconds() >= 1.0) {
                    Launcher.setPower(LAUNCHER_IN_POWER);
                    Intake.setPower(INTAKE_SHOOT_POWER);
                    shooterSpinningUp = false;
                    CurrentState = LiftState.RegTele;
                }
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

                Shooter.setPower(SHOOTER_REST_POWER);
                Intake.setPower(INTAKE_REST_POWER);

                Launcher.setPower(LAUNCHER_REST_POWER);
//                GrabberL.setPower(GRABBERL_REST_POWER);
//                GrabberR.setPower(GRABBERR_REST_POWER);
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

    // Drive and pose are each updated once per loop.
    public void move() {
        if (aimPhase != AimPhase.SEARCHING && aimPhase != AimPhase.ABORTED) {
            mecanumDrive.setDrivePowers(new PoseVelocity2d(new Vector2d(aimForward, 0), aimTurn));
        } else {
            mecanumDrive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x),
                    -gamepad1.right_stick_x));
        }
    }

    private void updateAim(Pose2d pose, PoseVelocity2d velocity) {
        aimForward = 0;
        aimTurn = 0;

        if (!gamepad1.right_bumper) {
            aimPhase = AimPhase.SEARCHING;
            aimColumn = Double.NaN;
            aimErrorPx = Double.NaN;
            insideAimDeadband = false;
            centeredReads = 0;
            backupDistance = 0;
            aimTagsSeen = 0;
            aimTagCount = 0;
            aimStatus = camera == null ? "no HuskyLens" : "hold gamepad1 right bumper";
            return;
        }
        if (CurrentState == LiftState.Stop) {
            abortAim("stopped");
            return;
        }
        if (aimPhase == AimPhase.ABORTED) {
            return;
        }
        if (camera == null) {
            aimStatus = "no HuskyLens";
            return;
        }
        if (CurrentState == LiftState.HiveShoot && !assistedShot) {
            return;
        }
        if (Math.abs(gamepad1.right_stick_x) > AIM_STICK_OVERRIDE
                || Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > AIM_STICK_OVERRIDE) {
            if (aimPhase == AimPhase.SEARCHING) {
                aimStatus = "release sticks to aim";
            } else {
                abortAim("manual override");
            }
            return;
        }
        if ((aimPhase == AimPhase.CENTERING || aimPhase == AimPhase.VERIFYING)
                && aimPhaseTimer.seconds() >= AIM_CENTER_TIMEOUT_S) {
            abortAim("centering timed out");
            return;
        }

        // Keep sampling while turning so a stale heading never drives the robot around.
        boolean newRead = aimLookTimer.seconds() >= AIM_LOOK_PERIOD_S;
        if (newRead) {
            double column;
            try {
                column = readHiveCenterPx();
            } catch (RuntimeException e) {
                abortAim("HuskyLens read failed");
                return;
            }
            double readTime = aimLookTimer.seconds();
            aimLookTimer.reset();
            if (readTime >= Math.max(0.35, 2 * AIM_LOOK_PERIOD_S) && aimPhase != AimPhase.SEARCHING) {
                abortAim("camera update delayed");
                return;
            }
            if (Double.isNaN(column)) {
                aimErrorPx = Double.NaN;
                centeredReads = 0;
                insideAimDeadband = false;
                if (aimPhase == AimPhase.BACKING_UP || aimPhase == AimPhase.VERIFYING
                        || aimPhase == AimPhase.READY) {
                    abortAim("tag lost");
                } else {
                    aimStatus = "looking for AprilTag";
                }
                return;
            }

            aimColumn = column;
            aimErrorPx = column - AIM_TARGET_PX;
            if (aimPhase == AimPhase.SEARCHING) {
                aimPhase = AimPhase.CENTERING;
                aimPhaseTimer.reset();
            }
        }
        if (Double.isNaN(aimErrorPx)) {
            return;
        }

        if (aimPhase == AimPhase.BACKING_UP) {
            updateBackup(pose);
            return;
        }

        double errorMagnitude = Math.abs(aimErrorPx);
        double exitTolerance = Math.max(AIM_TOLERANCE_PX, AIM_REAIM_PX);
        if (aimPhase == AimPhase.READY) {
            if (errorMagnitude <= exitTolerance) {
                return;
            }
            aimPhase = AimPhase.VERIFYING;
            aimPhaseTimer.reset();
            centeredReads = 0;
        }

        double tolerance = insideAimDeadband ? exitTolerance : AIM_TOLERANCE_PX;
        insideAimDeadband = errorMagnitude <= tolerance;
        if (!insideAimDeadband) {
            centeredReads = 0;
            // A tag to the right requires a clockwise (negative Road Runner) turn.
            double direction = -Math.signum(AIM_DIRECTION * aimErrorPx);
            double power = Math.max(AIM_MIN_TURN, AIM_KP * errorMagnitude)
                    - AIM_KD * velocity.angVel * direction;
            aimTurn = direction * Range.clip(power, 0, AIM_MAX_TURN);
            aimStatus = "centering on hive";
            return;
        }

        aimStatus = aimPhase == AimPhase.VERIFYING ? "checking aim after backup" : "settling on tag";
        if (Math.abs(velocity.angVel) >= AIM_SETTLE_SPIN
                || Math.hypot(velocity.linearVel.x, velocity.linearVel.y) >= AIM_SETTLE_SPEED) {
            centeredReads = 0;
        } else if (newRead && ++centeredReads >= AIM_SETTLE_READS) {
            if (aimPhase == AimPhase.CENTERING && AIM_BACKUP_IN > 0) {
                backupStart = pose;
                aimPhase = AimPhase.BACKING_UP;
                aimPhaseTimer.reset();
                aimStatus = "backing up";
            } else {
                aimPhase = AimPhase.READY;
                aimStatus = "ready to shoot";
                gamepad1.rumble(250);
            }
        }
    }

    private void updateBackup(Pose2d pose) {
        // Measure displacement along the robot's forward axis when the backup started.
        double heading = backupStart.heading.toDouble();
        double dx = pose.position.x - backupStart.position.x;
        double dy = pose.position.y - backupStart.position.y;
        backupDistance = -(dx * Math.cos(heading) + dy * Math.sin(heading));

        if (!Double.isFinite(backupDistance) || backupDistance < -0.5) {
            abortAim("backup odometry error");
        } else if (Math.abs(aimErrorPx) > 2 * Math.max(AIM_TOLERANCE_PX, AIM_REAIM_PX)) {
            abortAim("aim drifted during backup");
        } else if (backupDistance >= AIM_BACKUP_IN) {
            aimPhase = AimPhase.VERIFYING;
            aimPhaseTimer.reset();
            insideAimDeadband = false;
            centeredReads = 0;
            aimStatus = "checking aim after backup";
        } else if (aimPhaseTimer.seconds() >= AIM_BACKUP_TIMEOUT_S) {
            abortAim("backup timed out");
        } else {
            aimForward = -Range.clip(AIM_BACKUP_POWER, 0, 0.30);
        }
    }

    private void abortAim(String reason) {
        aimPhase = AimPhase.ABORTED;
        aimStatus = reason + " - release aim bumper to retry";
    }

    // Reads the HuskyLens and returns the image column (0-319) of the hive's tag cluster, or NaN if no tag.
    // Group nearby tags and aim at their average column. Acquire the cluster closest to
    // AIM_TARGET_PX, then use its previous column to follow it across reads.
    private double readHiveCenterPx() {
        HuskyLens.Block[] blocks = camera.blocks();   // empty array when nothing is seen
        aimTagsSeen = 0;
        aimTagCount = 0;
        if (blocks == null || blocks.length == 0) {
            return Double.NaN;
        }

        int[] columns = new int[blocks.length];
        int n = 0;
        for (HuskyLens.Block b : blocks) {
            if (b.id >= AIM_MIN_ID && b.id <= AIM_MAX_ID && b.x >= 0 && b.x < HUSKY_WIDTH_PX) {
                columns[n++] = b.x;
            }
        }
        aimTagsSeen = n;
        if (n == 0) {
            return Double.NaN;
        }
        Arrays.sort(columns, 0, n);

        // Follow the same cluster across reads, even when another one is nearer the image center.
        boolean tracking = !Double.isNaN(aimColumn);
        double reference = tracking ? aimColumn : AIM_TARGET_PX;
        double bestCenter = Double.NaN;
        double bestDistance = tracking ? AIM_CLUSTER_GAP_PX : Double.POSITIVE_INFINITY;
        double sum = 0;
        int count = 0;
        for (int i = 0; i < n; i++) {
            sum += columns[i];
            count++;
            boolean clusterEnds = (i == n - 1) || (columns[i + 1] - columns[i] > AIM_CLUSTER_GAP_PX);
            if (clusterEnds) {
                double center = sum / count;
                double distance = Math.abs(center - reference);
                if (distance < bestDistance) {
                    bestDistance = distance;
                    bestCenter = center;
                    aimTagCount = count;
                }
                sum = 0;
                count = 0;
            }
        }
        return bestCenter;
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
