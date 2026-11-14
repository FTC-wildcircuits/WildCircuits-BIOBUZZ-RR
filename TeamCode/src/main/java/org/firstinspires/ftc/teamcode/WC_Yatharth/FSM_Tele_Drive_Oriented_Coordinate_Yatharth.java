package org.firstinspires.ftc.teamcode.WC_Yatharth;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@TeleOp(name = "AAAAAA_FSM drive coordinate oriented Teleop")
public class FSM_Tele_Drive_Oriented_Coordinate_Yatharth extends OpMode {

    private MecanumDrive mecanumDrive;

    public enum LiftState {
        RegTele,
        Intake,
        OutTake,
        DrivePoint,
        Transfer,
        RTransfer,
        HiveShoot,
        Stop,
        Begin,
        AutoAlign
    }

    // Declare OpMode members and variables
    ElapsedTime runtime = new ElapsedTime();

    DcMotor lf_drive;
    DcMotor rf_drive;
    DcMotor lb_drive;
    DcMotor rb_drive;

    DcMotor Shooter = null;
    DcMotor Intake = null;

    CRServo Launcher = null;
    ElapsedTime launchtimer = new ElapsedTime();

    private IMU robotImu = null;

    private LiftState CurrentState;
    private boolean EmergencyStop;

    // RoadRunner Action storage for non-blocking AutoAlign
    private Action driveToTargetAction = null;

    // Servo Variables
    public final double MIN_POSITION = 0.0;
    public final double MAX_POSITION = 1.0;
    public double positionAdjustment = 0.01;
    public double LAUNCHER_IN_POWER = 1.0;
    public double LAUNCHER_REST_POWER = 0.0;
    public double LAUNCHER_REVERSE_POWER = -1.0;
    public boolean launchtimerstarted = false;

    // Timer Variables
    public double launchDuration = 10.0;
    public int CRLauncherTimer = 120;
    public int IntakeMotorTimer = 120;
    public int ShooterMotorTimer = 120;
    double launcherclip;
    public double servoPosition = 0.0;

    // Motor Variables
    public double SHOOTER_SHOOT_POWER = 0.55;
    public double SHOOTER_REST_POWER = 0.0;
    public double SHOOTER_REVERSE_POWER = -0.55;
    public double INTAKE_IN_POWER = 1.0;
    public double INTAKE_SHOOT_POWER = 1.0;
    public double INTAKE_REST_POWER = 0.0;
    public double INTAKE_REVERSE_POWER = -1.0;
    public double DRIVEMOTOR_POWER_ZERO = 0.0;
    double shooterclip;

    // Road Runner point-to-point action storage
    private Action driveAction = null;

    // Configurable Coordinate Targets (Tunable in FTC Dashboard)
    public static double Coord1_X = -4.4;
    public static double Coord1_Y = 0;
    public static double Coord1_HEADING = 0; // radians

    public static double Coord2_X = -4.0;
    public static double Coord2_Y = -30.0;
    public static double Coord2_HEADING = 45.0; // radians

    // Configurable Coordinate Targets (Tunable in FTC Dashboard)
    public static double Coord3_X = -4;
    public static double Coord3_Y = 30;
    public static double Coord3_HEADING = -45.0; // radians

    public static double Coord4_X = -129;
    public static double Coord4_Y = 0;
    public static double Coord4_HEADING = 180; // radians

    // Wait Variables
    public static double action_wait = 0.1;
    public static double pause = 1.5
            ;

    @Override
    public void init() {
        //Pose2d InitialPose = new Pose2d(0, 0, 0);     // Beginning pose
        Pose2d InitialPose = PoseStorage.currentPose;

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
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Intake.setDirection(DcMotor.Direction.FORWARD);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Launcher = hardwareMap.get(CRServo.class, "Launcher");
        Launcher.setDirection(CRServo.Direction.FORWARD);

        // Initialize the IMU for Field-Centric Drive
        robotImu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters imuParameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        ));
        robotImu.initialize(imuParameters);

        CurrentState = LiftState.RegTele;
        EmergencyStop = false;
    }

    @Override
    public void loop() {
        //move();
        // Update localizer pose estimate every cycle
        if (CurrentState != LiftState.AutoAlign) {
            mecanumDrive.updatePoseEstimate();
        }
        Pose2d currentpose = mecanumDrive.localizer.getPose();

        // Displaying Telemetry
        telemetry.addData("State", CurrentState);
        telemetry.addData("Current Pose X/Y", currentpose.position);
        telemetry.addData("Current Pose Heading", currentpose.heading);
        telemetry.addData("Shooter Power", Shooter.getPower());
        telemetry.addData("Intake Power", Intake.getPower());
        telemetry.addData("Launcher Power", Launcher.getPower());
        telemetry.update();

        switch (CurrentState) {
            case RegTele:
                move();
                TeleOperations();

                // State transition conditions based on gamepad
                // Trigger autonomous movement to (5, 5, 180 deg) on gamepad1.x
                if (gamepad1.x
                ) {
                    driveToTargetAction = mecanumDrive.actionBuilder(currentpose)
                            .strafeToLinearHeading(new Vector2d(Coord1_X, Coord1_Y), Math.toRadians(Coord1_HEADING))
                            .build();
                    CurrentState = LiftState.AutoAlign;
                    break;
                } else /*if (gamepad1.y) {
                    driveToTargetAction = mecanumDrive.actionBuilder(currentpose)
                            .strafeToLinearHeading(new Vector2d(Coord2_X, Coord2_Y), Math.toRadians(Coord2_HEADING))
                            .build();
                    CurrentState = LiftState.AutoAlign;
                    break;
                } else if (gamepad1.a) {
                    driveToTargetAction = mecanumDrive.actionBuilder(currentpose)
                            .strafeToLinearHeading(new Vector2d(Coord3_X, Coord3_Y), Math.toRadians(Coord3_HEADING))
                            .build();
                    CurrentState = LiftState.AutoAlign;
                    break;
                } else*/ if (gamepad1.b) {
                    driveToTargetAction = mecanumDrive.actionBuilder(currentpose)
                            .strafeToLinearHeading(new Vector2d(Coord4_X, Coord4_Y), Math.toRadians(Coord4_HEADING))
                            .build();
                    CurrentState = LiftState.AutoAlign;
                    break;
                }
                if (gamepad2.x) {
                    CurrentState = LiftState.Intake;
                } else if (gamepad2.y) {
                    CurrentState = LiftState.OutTake;
                } else if (gamepad2.right_bumper) {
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
                break;

            case AutoAlign:
                // Driver override check: cancel auto-drive if joysticks are touched
                if (Math.abs(gamepad1.left_stick_y) > 0.1 ||
                        Math.abs(gamepad1.left_stick_x) > 0.1 ||
                        Math.abs(gamepad1.right_stick_x) > 0.1) {

                    lf_drive.setPower(0);
                    rf_drive.setPower(0);
                    lb_drive.setPower(0);
                    rb_drive.setPower(0);
                    CurrentState = LiftState.RegTele;
                    break;
                }

                // Non-blocking execution of the RoadRunner action
                TelemetryPacket packet = new TelemetryPacket();
                boolean isRunning = driveToTargetAction.run(packet);

                if (!isRunning) {
                    CurrentState = LiftState.RegTele;
                }
                break;

            case Intake:
                move();
                Shooter.setPower(SHOOTER_REST_POWER);
                Launcher.setPower(LAUNCHER_REST_POWER);
                Actions.runBlocking(new ParallelAction(
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER)
                ));
                CurrentState = LiftState.RegTele;
                break;

            case OutTake:
                move();
                Actions.runBlocking(new ParallelAction(
                        new MotorActionContinuous(Intake, INTAKE_REVERSE_POWER)
                ));
                CurrentState = LiftState.RegTele;
                break;

            case DrivePoint:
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

            case HiveShoot:
                move();
                Actions.runBlocking(new SequentialAction(
                        new MotorActionContinuous(Shooter, SHOOTER_SHOOT_POWER),
                        new SleepAction(pause),
                        new ParallelAction(
                                new CRServo_Action_Continuous(Launcher, LAUNCHER_IN_POWER),
                                new MotorActionContinuous(Intake, INTAKE_SHOOT_POWER)
                        )));
                CurrentState = LiftState.RegTele;
                break;

            case Transfer:
                move();
                Actions.runBlocking(new ParallelAction(
                        new CRServo_Action_Continuous(Launcher, LAUNCHER_IN_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER),
                        new MotorActionContinuous(Shooter, SHOOTER_SHOOT_POWER)
                ));
                CurrentState = LiftState.RegTele;
                break;

            case RTransfer:
                move();
                Actions.runBlocking(new SequentialAction(
                        new CRServo_Action_Continuous(Launcher, LAUNCHER_REVERSE_POWER),
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER),
                        new MotorActionContinuous(Shooter, SHOOTER_SHOOT_POWER)
                ));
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
                        new MotorActionContinuous(Intake, INTAKE_IN_POWER)
                ));
                CurrentState = LiftState.RegTele;
                break;
        }
    }

    // Driving Using Roadrunner MecanumDrive Class
    public void move() {
        double lfPower;
        double rfPower;
        double rbPower;
        double lbPower;

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

        lfPower = (y + x + rx) / denominator;
        lbPower = (y - x + rx) / denominator;
        rfPower = (y - x - rx) / denominator;
        rbPower = (y + x - rx) / denominator;

        lf_drive.setPower(lfPower);
        lb_drive.setPower(lbPower);
        rf_drive.setPower(rfPower);
        rb_drive.setPower(rbPower);
    }

    public void TeleOperations() {
        // Additional teleop manual actions can be added here if needed
    }

    // RoadRunner Actions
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
            return false;
        }
    }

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
            return false;
        }
    }
}