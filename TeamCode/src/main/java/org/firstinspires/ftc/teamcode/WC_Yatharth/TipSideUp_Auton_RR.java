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
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "Tipped Up RR Autonomous")
public class TipSideUp_Auton_RR extends LinearOpMode {

    // Time into the Autonomous round
    public ElapsedTime runtime = new ElapsedTime();

    // Declare OpMode members and variables

    DcMotor Shooter = null;
    DcMotor Intake = null;

//    CRServo GrabberL = null;
//    CRServo GrabberR = null;

    CRServo Launcher = null;
  //  private HuskyLens huskyLens = null;

    // Servo Variables

    public final double MIN_POSITION = 0.0;
    public final double MAX_POSITION = 1.0;
    public double positionAdjustment = 0.01;
    public double GRABBERL_IN_POWER = 1.0;
    public double GRABBERR_IN_POWER = 1.0;
    public double GRABBERL_REST_POWER = 0.0;
    public double GRABBERR_REST_POWER = 0.0;
    public double GRABBERL_REVERSE_POWER = -1.0;
    public double GRABBERR_REVERSE_POWER = -1.0;
    public double LAUNCHER_IN_POWER = 1.0;
    public double LAUNCHER_REST_POWER = 0.0;
    public double LAUNCHER_REVERSE_POWER = -1.0;
    public boolean launchtimerstarted = false;

    // Timer Variables
    public double launchDuration = 10.0;
    public int CRGrabberTimer = 10;
    public int CRLauncherTimer = 10;
    public int IntakeMotorTimer = 10;


    public double ShooterMotorTimer = 20;
    double launcherclip;
    public double servoPosition = 0.0;

    // Motor Variables
    public double SHOOTER_SHOOT_POWER = 0.55045;
    public double SHOOTER_REST_POWER = 0.0;
    public double SHOOTER_REVERSE_POWER = -0.55045;
    public double INTAKE_IN_POWER = 1.0;
    public double INTAKE_REST_POWER = 0.0;
    public double INTAKE_REVERSE_POWER = -1.0;
    public double DRIVEMOTOR_POWER_ZERO = 0.0;
    double shooterclip;

    // Wait Variables
    public static double action_wait = 0.1;
    public static double pause = 2.0;

    @Override
    public void runOpMode() throws InterruptedException {
        Pose2d InitialPose = new Pose2d(0,0,0);     // Beginning pose

        //Importing the hardware maps for all drive motors and setting the robot position
        MecanumDrive drive = new MecanumDrive(hardwareMap, InitialPose);

        // Initialize the hardware map - Motors and Servos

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
//        GrabberR.setDirection(CRServo.Direction.FORWARD);

        Launcher = hardwareMap.get(CRServo.class, "Launcher");
        Launcher.setDirection(CRServo.Direction.FORWARD);

        // Initialize the HuskyLens and check communication
      /*  huskyLens = hardwareMap.get(HuskyLens.class, "HuskyLens");
        if (!huskyLens.knock()) {
            telemetry.addData(">>", "Problem communicating with HuskyLens!");
        } else {
            telemetry.addData(">>", "HuskyLens Initialized Successfully!");
        }

        // Set HuskyLens algorithm (Change to COLOR_RECOGNITION if using color blobs)
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);*/




        //telemetry.addData("Current Pose", currentpose.heading);

        runtime.reset();

        waitForStart();

        if (isStopRequested()) return;

        Actions.runBlocking(
                new SequentialAction(
                        //Move to the shooting position
                        drive.actionBuilder(new Pose2d(0,0,Math.toRadians(0)))
                                .lineToX(-4.4)
                                .build(),

                        // Start the shooter first
                        new MotorActionContinuous(Shooter,SHOOTER_SHOOT_POWER),
                        new SleepAction(pause),

                        //Start Launcher and Intake in parallel and run for 10sec
                        new ParallelAction(
                                new CRServo_Action_Continuous(Launcher, LAUNCHER_IN_POWER),
                                new MotorActionContinuous(Intake,INTAKE_IN_POWER)
                        ),
                        new SleepAction(ShooterMotorTimer),

                        //Shut down shooter and launcher but let intake run
                        new ParallelAction(
                                new MotorActionContinuous(Shooter,SHOOTER_REST_POWER),
                                new CRServo_Action_Continuous(Launcher, LAUNCHER_REST_POWER),
                                new MotorActionContinuous(Intake,INTAKE_REST_POWER)
                        ),

                        //Drive to garden for Intake
                        /*drive.actionBuilder(new Pose2d(-6,0,Math.toRadians(0)))
                                .strafeToLinearHeading(new Vector2d(-2,-60), Math.toRadians(270))
                                .build(),*/

                        //Drive to Parking
                        drive.actionBuilder(new Pose2d(-4.4,0,Math.toRadians(0)))
                                .strafeToLinearHeading(new Vector2d(-10,-24), Math.toRadians(0))
                                .strafeTo(new Vector2d(-95, -50))
                                .build()

                        //Shut down Intake
                        //new MotorActionContinuous(Intake,INTAKE_REST_POWER)
                )
        );
        PoseStorage.currentPose = drive.localizer.getPose();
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
            if (timer == null)  {
                timer = new ElapsedTime();
                motor.setPower(power);
            }
            if (timer.seconds() < time) {
                return true;
            } else {
                motor.setPower(0);
                return false;
            }
        }
    }

    // CRServo Action build for roadrunner to use
    public static class CRServo_Action implements Action {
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
            if (timer == null) {
                timer = new ElapsedTime();
                crServo.setPower(power);
            }

            if (timer.seconds() < seconds) {
                return true;
            } else {
                crServo.setPower(0);
                return false;
            }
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
