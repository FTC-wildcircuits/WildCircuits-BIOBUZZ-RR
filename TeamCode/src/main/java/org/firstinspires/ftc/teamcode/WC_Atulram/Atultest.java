package org.firstinspires.ftc.teamcode.WC_Atulram;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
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

@Config   // (new) lets you tune the public static AIM_ numbers live in FTC Dashboard
//@TeleOp(name = "AAA_FSM Roadrunner Teleop")
public class Atultest extends OpMode {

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

    HuskyLens camera = null;   // (new) used by the hive auto-aim, see HIVE AUTO-AIM below

    private LiftState CurrentState;
    private boolean EmergencyStop;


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

    // =====================================================================================
    // HIVE AUTO-AIM (new)
    //
    //   HOLD gamepad1 right bumper -> the robot turns by itself to face the hive's AprilTags.
    //     - left stick still drives, and moving the right stick takes the turning back
    //     - gamepad1 buzzes when the robot is lined up
    //     - gamepad2 right bumper (HiveShoot) waits for the lock while the aim button is held
    //
    //   The HuskyLens only says WHERE the hive is. The turn itself runs on Roadrunner's heading
    //   (localizer pose + spin speed), so camera lag can't make the robot wobble.
    //
    //   Tuning order (every AIM_ value can be edited live in FTC Dashboard):
    //     1. Robot turns AWAY from the hive?        -> AIM_DIRECTION = -1
    //     2. Stops short, then nudges again?        -> raise HUSKY_HFOV_DEG   (overshoots? lower it)
    //     3. Wobbles around the target?             -> lower AIM_KP or raise AIM_KD
    //     4. Stalls a little before the target?     -> raise AIM_KS
    //     5. Shots land RIGHT of the hive?          -> raise AIM_TARGET_PX    (land LEFT? lower it)
    // =====================================================================================
    private static final double HUSKY_WIDTH_PX = 320;   // HuskyLens image is 320 x 240

    public static double AIM_DIRECTION = 1.0;       // -1 if the robot turns away from the hive (camera upside down / facing backwards)
    public static double AIM_TARGET_PX = 160;       // image column the hive should sit on when the shooter is pointed at it (160 = dead center)
    public static double HUSKY_HFOV_DEG = 60;       // HuskyLens horizontal field of view in degrees - a starting guess, tune per step 2
    public static double AIM_KP = 1.0;              // turn power per radian of heading error
    public static double AIM_KD = 0.05;             // damping: turn power per rad/s of spin (0 = off)
    public static double AIM_KS = 0.08;             // minimum turn power so the robot really starts moving
    public static double AIM_MAX_TURN = 0.6;        // turn power limit while aiming
    public static double AIM_TOLERANCE_DEG = 1.5;   // "lined up" when within this many degrees
    public static double AIM_LOOK_PERIOD_S = 0.08;  // ask the camera where the hive is this often
    public static double AIM_LOOK_MAX_SPIN = 0.25;  // ...but only while spinning slower than this (rad/s) so the picture isn't stale
    public static double AIM_STICK_OVERRIDE = 0.2;  // right stick past this = driver steers, the lock lets go
    public static double AIM_SHOOT_WAIT_S = 1.5;    // HiveShoot waits this long for the lock, then fires anyway
    public static int AIM_MAX_MISSES = 3;           // camera looks in a row with no tag before the lock is dropped
    public static int AIM_CLUSTER_GAP_PX = 45;      // tags closer together than this count as one hive cluster
    // The HuskyLens can't read a tag's printed number (30-45). It reports 0 for tags it hasn't been taught and
    // 1, 2, 3... (order learned) for ones you taught it. Set AIM_MIN_ID = 1 to ignore tags you haven't taught it.
    public static int AIM_MIN_ID = 0;
    public static int AIM_MAX_ID = 255;

    private boolean aimHeld = false;       // aim button is down and the camera exists
    private boolean aimLocked = false;     // aim controller is steering (aimTurn replaces the right stick)
    private boolean aimHasTarget = false;
    private boolean aimAligned = false;
    private boolean aimWasAligned = false;
    private double aimTargetHeading = 0;   // radians, Roadrunner heading we want to end up at
    private double aimTurn = 0;            // turn command from the aim controller (+ = counter-clockwise)
    private double aimErrorDeg = 0;
    private int aimMisses = 0;
    private int aimTagsSeen = 0;           // tags in the last camera read
    private int aimTagCount = 0;           // tags in the cluster being aimed at
    private String aimStatus = "off";
    private final ElapsedTime aimLookTimer = new ElapsedTime();
    private final ElapsedTime aimSeenTimer = new ElapsedTime();
    private final ElapsedTime aimShootTimer = new ElapsedTime();
    private PoseVelocity2d lastVel = new PoseVelocity2d(new Vector2d(0, 0), 0);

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

        // (new) HuskyLens - optional: if it's missing from the config the robot still drives,
        // the aim button just does nothing.
        try {
            camera = hardwareMap.get(HuskyLens.class, "HuskyLens");
            camera.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
            telemetry.addData("HuskyLens", camera.knock()
                    ? "connected"
                    : "NOT RESPONDING - check wiring and set its protocol to I2C");
        } catch (Exception e) {
            camera = null;
            telemetry.addData("HuskyLens", "not found in the robot config (name it \"HuskyLens\")");
        }
        telemetry.update();

        CurrentState = LiftState.RegTele;
        EmergencyStop = false;
    }

    public void loop() {

        updateAim();   // (new) decides whether the robot steers itself this loop
        move();
        Pose2d currentpose = mecanumDrive.localizer.getPose();

        // Displaying Telemetry
        telemetry.addData("State", CurrentState);
        telemetry.addData("Current Pose", currentpose.position);
        telemetry.addData("Current Pose", currentpose.heading);
        telemetry.addData("Shooter Power", Shooter.getPower());
        telemetry.addData("Intake Power", Intake.getPower());
//        telemetry.addData("GrabberL Power", GrabberR.getPower());
//        telemetry.addData("GrabberR Power", GrabberR.getPower());
        telemetry.addData("Launcher Power", Launcher.getPower());
        // telemetry.addData("Voltage", v);
        telemetry.addData("Aim", aimStatus);   // (new)
        if (aimHeld) {
            telemetry.addData("Aim error (deg)", "%.1f", aimErrorDeg);
            telemetry.addData("Tags seen / in cluster", aimTagsSeen + " / " + aimTagCount);
        }
        telemetry.update();

        switch (CurrentState) {
            case RegTele:
                move();
                // On Gamepad 1 if Needed
                TeleOperations();
                //Other States
                if (gamepad2.x) {
                    CurrentState = LiftState.Intake;
                } else if (gamepad2.y) {
                    CurrentState = LiftState.OutTake;
                } else if (gamepad2.right_bumper) {
                    aimShootTimer.reset();   // (new) starts the "wait for the aim lock" clock
                    CurrentState = LiftState.HiveShoot;
                } else if (gamepad2.b) {
                    CurrentState = LiftState.Transfer;
                } else if (gamepad2.left_bumper) {
                    CurrentState = LiftState.RTransfer;
                } else if (gamepad2.dpad_left) {
                    CurrentState = LiftState.Stop;
                } else if (gamepad2.start) {
                    CurrentState = LiftState.Begin;
                }
                telemetry.update();
                break;

            case Intake:
                move();
                Shooter.setPower(SHOOTER_REST_POWER);
                Launcher.setPower(LAUNCHER_REST_POWER);
                Actions.runBlocking(new ParallelAction(
//                        new CRServo_Action_Continuous(GrabberR, GRABBERR_IN_POWER),
//                        new CRServo_Action_Continuous(GrabberL, GRABBERL_IN_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER)

                ));
                telemetry.update();
                CurrentState = LiftState.RegTele;
                break;

            case OutTake:
                move();
                Actions.runBlocking(new ParallelAction(
//                        new CRServo_Action_Continuous(GrabberR, GRABBERR_REVERSE_POWER),
//                        new CRServo_Action_Continuous(GrabberL, GRABBERL_REVERSE_POWER),
                        new MotorActionContinuous(Intake, INTAKE_REVERSE_POWER)
                ));
                telemetry.update();
                CurrentState = LiftState.RegTele;
                break;

            case HiveShoot:
                move();
                // (new) Aim button held? Wait until the robot is lined up with the hive before firing.
                // Gives up after AIM_SHOOT_WAIT_S so a lost tag can never block a shot.
                // Aim button NOT held -> fires right away, exactly like before.
                if (aimHeld && !aimAligned && aimShootTimer.seconds() < AIM_SHOOT_WAIT_S) {
                    break;   // stay in HiveShoot and check again next loop
                }
                // (new) The shot below blocks for about a second, so make sure the aim isn't
                // leaving the robot spinning while it waits.
                if (aimLocked) {
                    aimTurn = 0;
                    move();
                }
//                GrabberR.setPower(GRABBERR_REST_POWER);
//                GrabberL.setPower(GRABBERL_REST_POWER);
                // v = hardwareMap.voltageSensor.iterator().next().getVoltage();
                Actions.runBlocking(new SequentialAction(
                        new MotorActionContinuous(Shooter, SHOOTER_SHOOT_POWER),
                        new SleepAction(1),
                        new ParallelAction(
                                new CRServo_Action_Continuous(Launcher, LAUNCHER_IN_POWER),
                                new MotorActionContinuous(Intake, INTAKE_SHOOT_POWER)
                        )));
                /*Shooter.setPower(SHOOTER_REST_POWER);
                Intake.setPower(INTAKE_REST_POWER);
                Launcher.setPower(LAUNCHER_REST_POWER);*/
                telemetry.update();
                CurrentState = LiftState.RegTele;
                break;

            case Transfer:
                move();
//                GrabberR.setPower(GRABBERR_REST_POWER);
//                GrabberL.setPower(GRABBERL_REST_POWER);
                Actions.runBlocking(new ParallelAction(
                        new CRServo_Action_Continuous(Launcher, LAUNCHER_IN_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER),
                        new MotorActionContinuous(Shooter, SHOOTER_SHOOT_POWER)
                ));
                /*Intake.setPower(INTAKE_REST_POWER);
                Launcher.setPower(LAUNCHER_REST_POWER);*/
                telemetry.update();
                CurrentState = LiftState.RegTele;
                break;

            case RTransfer:
                move();
//                GrabberR.setPower(GRABBERR_REST_POWER);
//                GrabberL.setPower(GRABBERL_REST_POWER);
                Actions.runBlocking(new SequentialAction(
                        new CRServo_Action_Continuous(Launcher, LAUNCHER_REVERSE_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER),
                        new MotorActionContinuous(Shooter, SHOOTER_SHOOT_POWER)
                ));
               /* Intake.setPower(INTAKE_REST_POWER);
                Launcher.setPower(LAUNCHER_REST_POWER);*/
                telemetry.update();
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
                EmergencyStop = true;

                if (gamepad2.dpad_left) {
                    EmergencyStop = false;
                    CurrentState = LiftState.RegTele;
                }
                break;

            // Only Pressed at the Start of Teleop
            case Begin:
                move();
                Actions.runBlocking(new ParallelAction(
//                        new CRServo_Action_Continuous(GrabberR, GRABBERR_IN_POWER),
//                        new CRServo_Action_Continuous(GrabberL, GRABBERL_IN_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER)
                ));
               /* Intake.setPower(INTAKE_REST_POWER);
                GrabberR.setPower(GRABBERR_REST_POWER);
                GrabberL.setPower(GRABBERL_REST_POWER);*/
                telemetry.update();
                CurrentState = LiftState.RegTele;
        }
    }

    // Driving Using Roadrunner MecanumDrive Class
    public void move() {
        //Driving
        double x = -gamepad1.left_stick_y;
        double y = -gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;

        // (new) While the hive auto-aim has a lock, it does the turning instead of the right stick
        if (aimLocked) {
            rx = aimTurn;
        }

        PoseVelocity2d drivePower = new PoseVelocity2d(new Vector2d(x, y), rx);

        // Use MecanumDrive class to drive the robot
        mecanumDrive.setDrivePowers(drivePower);
        lastVel = mecanumDrive.updatePoseEstimate(); // Update the drive to apply motor powers
    }

    // =====================================================================================
    // HIVE AUTO-AIM (new) - runs once per loop, BEFORE move()
    // =====================================================================================
    private void updateAim() {
        aimHeld = gamepad1.right_bumper && camera != null && !EmergencyStop;

        if (!aimHeld) {
            // Button released (or no camera / emergency stop): forget the lock, the right stick steers again
            aimLocked = false;
            aimHasTarget = false;
            aimAligned = false;
            aimWasAligned = false;
            aimMisses = 0;
            aimStatus = (camera == null) ? "no HuskyLens" : "off (hold gamepad1 right bumper)";
            return;
        }

        double heading = mecanumDrive.localizer.getPose().heading.toDouble();   // radians, + = counter-clockwise
        double spin = lastVel.angVel;                                          // rad/s, from Roadrunner

        // 1) Ask the camera where the hive is - only while the robot is turning slowly (so the picture
        //    isn't stale) and only every AIM_LOOK_PERIOD_S (so the I2C bus isn't flooded).
        if (aimLookTimer.seconds() >= AIM_LOOK_PERIOD_S && Math.abs(spin) < AIM_LOOK_MAX_SPIN) {
            aimLookTimer.reset();
            double hiveColumn = readHiveCenterPx();
            if (!Double.isNaN(hiveColumn)) {
                // Hive right of the target column -> we must turn clockwise -> a SMALLER Roadrunner heading
                double offset = AIM_DIRECTION * (columnToAngle(hiveColumn) - columnToAngle(AIM_TARGET_PX));
                aimTargetHeading = heading - offset;
                aimHasTarget = true;
                aimMisses = 0;
                aimSeenTimer.reset();
            } else if (++aimMisses >= AIM_MAX_MISSES) {
                aimHasTarget = false;   // hive lost for good: hand the turning back to the driver
            }
        }

        // 2) The driver can always take over: moving the right stick drops the lock.
        //    (Let go of the stick and it grabs the hive again as soon as the camera sees it.)
        double stickTurn = -gamepad1.right_stick_x;
        if (Math.abs(stickTurn) > AIM_STICK_OVERRIDE) {
            aimHasTarget = false;
        }

        aimLocked = aimHasTarget;
        if (!aimLocked) {
            aimTurn = 0;
            aimAligned = false;
            aimWasAligned = false;
            aimStatus = "searching - point roughly at the hive";
            return;
        }

        // 3) Turn to the locked heading using Roadrunner's pose: PD + a little push to beat friction
        double error = angleWrap(aimTargetHeading - heading);   // + = hive is to our left (counter-clockwise)
        double tolerance = Math.toRadians(AIM_TOLERANCE_DEG);
        if (Math.abs(error) <= tolerance) {
            aimTurn = 0;
        } else {
            aimTurn = AIM_KP * error + Math.copySign(AIM_KS, error) - AIM_KD * spin;
            aimTurn = Range.clip(aimTurn, -AIM_MAX_TURN, AIM_MAX_TURN);
        }

        // 4) "Lined up" = inside tolerance, nearly still, and the camera confirmed it in the last half second
        aimAligned = Math.abs(error) <= tolerance
                && Math.abs(spin) < AIM_LOOK_MAX_SPIN
                && aimMisses == 0
                && aimSeenTimer.seconds() < 0.5;
        if (aimAligned && !aimWasAligned) {
            gamepad1.rumble(250);   // buzz the driver: ready to shoot
        }
        aimWasAligned = aimAligned;

        aimErrorDeg = Math.toDegrees(error);
        aimStatus = aimAligned ? "LINED UP - shoot!" : "turning to hive";
    }

    // Reads the HuskyLens and returns the image column (0-319) of the hive's tag cluster, or NaN if no tag.
    // Tags are grouped into clusters (a gap of AIM_CLUSTER_GAP_PX or more starts a new cluster); the cluster
    // closest to AIM_TARGET_PX wins, and we aim at the average column of its tags. That keeps the robot
    // from averaging in the other alliance's hive, which can be in the same picture.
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
            if (b.id >= AIM_MIN_ID && b.id <= AIM_MAX_ID) {
                columns[n++] = b.x;
            }
        }
        aimTagsSeen = n;
        if (n == 0) {
            return Double.NaN;
        }
        Arrays.sort(columns, 0, n);   // left -> right

        double bestCenter = Double.NaN;
        double bestDistance = Double.MAX_VALUE;
        double sum = 0;
        int count = 0;
        for (int i = 0; i < n; i++) {
            sum += columns[i];
            count++;
            boolean clusterEnds = (i == n - 1) || (columns[i + 1] - columns[i] > AIM_CLUSTER_GAP_PX);
            if (clusterEnds) {
                double center = sum / count;
                double distance = Math.abs(center - AIM_TARGET_PX);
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

    // Image column -> angle (radians) away from the camera's straight-ahead; + = right of center
    private static double columnToAngle(double column) {
        double focalLengthPx = (HUSKY_WIDTH_PX / 2.0) / Math.tan(Math.toRadians(HUSKY_HFOV_DEG) / 2.0);
        return Math.atan((column - HUSKY_WIDTH_PX / 2.0) / focalLengthPx);
    }

    private static double angleWrap(double radians) {
        while (radians > Math.PI) radians -= 2 * Math.PI;
        while (radians < -Math.PI) radians += 2 * Math.PI;
        return radians;
    }

    // Basic Teleop Functions
    public void TeleOperations() {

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