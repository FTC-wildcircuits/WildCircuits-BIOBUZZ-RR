package org.firstinspires.ftc.teamcode.WC_Atulram;
//this is new code made using AI+webcam distance finder I made, this is UPDATED, for autoALIGN so we know what code is exactly what!!--Last edit made by AS
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.mechanisms.AprilTagWebcam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;

@Config
//@TeleOp(name = "WC Atul - AprilTag Aim" )
public class FSM_Tele_Atulram extends OpMode {
    // Road Runner axes: forward, left, counterclockwise. The old backup was +X,
    // so this starts with the camera looking toward the robot's -X end.
    public static double CAMERA_YAW_DEG = 180;
    public static double CAMERA_PITCH_UP_DEG = 0;
    public static double CAMERA_FORWARD_IN = 0;
    public static double CAMERA_LEFT_IN = 0;

    // -1 accepts either Hive. 30–45 selects the cell containing that printed tag.
    public static int HIVE_TAG_ID = -1;
    public static double HIVE_STANDOFF_IN = 15;
    public static double MAX_ALIGN_POWER = 0.32;
    public static double MAX_REVERSE_POWER = 0.32;

    private static final double MIN_REVERSE_IN = 2;
    private static final double MAX_REVERSE_IN = 18;
    private static final double SAVED_RANGE_MAX_AGE_S = 5;
    private static final double STICK_OVERRIDE = 0.18;
    private static final double FLYWHEEL_SPINUP_S = 1.0;
    private static final double TRANSFER_POWER = 0.55;
    private static final double FRAME_MAX_AGE_S = 0.30;
    private static final double LOCK_TIMEOUT_S = 1.25;
    private static final double TAG_LOST_TIMEOUT_S = 0.75;
    private static final double ALIGN_TIMEOUT_S = 10.0;
    private static final double ODOMETRY_TIMEOUT_S = 6.0;
    private static final double STALL_TIMEOUT_S = 1.1;
    private static final double MAX_TAG_OFF_AXIS = Math.toRadians(18);
    private static final double STAGE_HEADING_TOLERANCE = Math.toRadians(3);
    private static final double REVERSE_HEADING_TOLERANCE = Math.toRadians(1.5);
    private static final double SQUARE_SETTLE_S = 0.25;
    private static final double SQUARE_TIMEOUT_S = 3.0;

    private enum Phase {
        IDLE, ACQUIRE, STAGE, SQUARE, REVERSE, READY
    }

    private final AprilTagWebcam webcam = new AprilTagWebcam();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime tagTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime progressTimer = new ElapsedTime();
    private final ElapsedTime flywheelTimer = new ElapsedTime();

    private MecanumDrive drive;
    private DcMotor shooter;
    private DcMotor intake;
    private CRServo launcher;
    private Phase phase = Phase.IDLE;
    private Pose2d moveStart;
    private Pose2d moveTarget;
    private double facingHiveHeading;
    private double startHeading;
    private double confirmedHiveHeading = Double.NaN;
    private Vector2d confirmedHiveCenter;
    private Vector2d reverseHiveCenter;
    private long confirmedHiveTime;
    private int confirmedHiveCell = -1;
    private Vector2d previousStableCenter;
    private double previousStableHeading;
    private int consistentFrames;
    private double reverseDistance;
    private double hiveDepth = Double.NaN;
    private double reverseHeading;
    private double reverseHeadingError;
    private double moveProgress;
    private double bestMoveError;
    private double stageLeftError;
    private double stageHeadingError;
    private double driveForward;
    private double driveLeft;
    private double driveTurn;
    private int lockedCell = -1;
    private int lastTagId = -1;
    private long lastFrameTime = Long.MIN_VALUE;
    private int settledFrames;
    private boolean settling;
    private boolean stopLatched;
    private boolean stopWasPressed;
    private boolean aimWasPressed;
    private boolean shootWasPressed;
    private boolean shooting;
    private boolean feeding;
    private String aimStatus = "Tap gamepad1 right bumper to align";

    @Override
    public void init() {
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        drive.rightFront.setDirection(DcMotor.Direction.FORWARD);
        drive.rightBack.setDirection(DcMotor.Direction.FORWARD);

        shooter = hardwareMap.get(DcMotor.class, "Shooter");
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake = hardwareMap.get(DcMotor.class, "Intake");
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher = hardwareMap.get(CRServo.class, "Launcher");
        launcher.setDirection(CRServo.Direction.REVERSE);
        stopMechanisms();

        webcam.init(hardwareMap, telemetry);
        addTelemetry();
    }

    @Override
    public void init_loop() {
        drive.updatePoseEstimate();
        webcam.update();
        addTelemetry();
    }

    @Override
    public void start() {
        drive.updatePoseEstimate();
        startHeading = drive.localizer.getPose().heading.toDouble();
    }

    @Override
    public void loop() {
        boolean stopPressed = gamepad2.x;
        if (stopPressed && !stopWasPressed) {
            stopLatched = !stopLatched;
        }
        stopWasPressed = stopPressed;

        boolean aimPressed = gamepad1.right_bumper;
        boolean startAim = aimPressed && !aimWasPressed;
        aimWasPressed = aimPressed;
        boolean shootPressed = gamepad2.right_bumper;
        boolean startShot = shootPressed && !shootWasPressed;
        shootWasPressed = shootPressed;

        boolean stickOverride = driverOverride();
        boolean mechanismOverride = gamepad2.y || gamepad2.b
                || gamepad2.left_bumper || gamepad2.start || gamepad2.dpad_up
                || gamepad2.dpad_down || gamepad2.dpad_right;

        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        webcam.update();
        driveForward = 0;
        driveLeft = 0;
        driveTurn = 0;

        boolean wasAligning = isAligning();
        if (stopLatched) {
            cancelAlignment("Emergency stop. Press operator X again to resume.");
            stopMechanisms();
        } else if (wasAligning && (startAim || stickOverride || mechanismOverride)) {
            cancelAlignment("Alignment canceled");
        } else if (startAim && !stickOverride && !mechanismOverride && !shooting) {
            if (validAimSettings()) {
                stopMechanisms();
                lockedCell = -1;
                lastTagId = -1;
                lastFrameTime = Long.MIN_VALUE;
                settledFrames = 0;
                consistentFrames = 0;
                moveProgress = 0;
                reverseDistance = 0;
                hiveDepth = Double.NaN;
                if (webcam.isStreaming()) {
                    enterPhase(Phase.ACQUIRE, "Looking for a Hive cell");
                } else {
                    beginFallbackSquare();
                }
            } else {
                aimStatus = "Check Hive alignment settings";
            }
        } else if (phase == Phase.READY && stickOverride) {
            cancelAlignment("Manual drive");
        }

        if (isAligning()) {
            updateAlignment(pose);
        } else if (!stopLatched) {
            driveForward = -gamepad1.left_stick_y;
            driveLeft = -gamepad1.left_stick_x;
            driveTurn = -gamepad1.right_stick_x;
        }
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(driveForward, driveLeft), driveTurn));

        if (!stopLatched && !stopPressed && !isAligning()) {
            // A press during automatic motion cannot become a delayed shot.
            updateMechanisms(startShot && !wasAligning, shootPressed);
        }
        addTelemetry();
    }

    private void updateMechanisms(boolean startShot, boolean shootPressed) {
        if (shooting) {
            if (!shootPressed) {
                stopMechanisms();
            } else if (!feeding && flywheelTimer.seconds() >= FLYWHEEL_SPINUP_S) {
                intake.setPower(1);
                launcher.setPower(1);
                feeding = true;
            }
            return;
        }

        if (startShot) {
            intake.setPower(0);
            launcher.setPower(0);
            shooter.setPower(1);
            flywheelTimer.reset();
            shooting = true;
            return;
        }

        if (gamepad2.dpad_up) {
            launcher.setPower(1);
        } else if (gamepad2.dpad_down) {
            launcher.setPower(-1);
        } else if (gamepad2.dpad_right) {
            launcher.setPower(0);
        }

        if (gamepad2.y) {
            intake.setPower(-1);
        } else if (gamepad2.b || gamepad2.left_bumper) {
            launcher.setPower(gamepad2.b ? 1 : -1);
            intake.setPower(1);
            shooter.setPower(TRANSFER_POWER);
        } else if (gamepad2.start) {
            intake.setPower(1);
        }
    }

    private void stopMechanisms() {
        if (shooter != null) {
            shooter.setPower(0);
        }
        if (intake != null) {
            intake.setPower(0);
        }
        if (launcher != null) {
            launcher.setPower(0);
        }
        shooting = false;
        feeding = false;
    }

    private boolean driverOverride() {
        return Math.abs(gamepad1.right_stick_x) > STICK_OVERRIDE
                || Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > STICK_OVERRIDE;
    }

    private boolean isAligning() {
        return phase == Phase.ACQUIRE || phase == Phase.STAGE
                || phase == Phase.SQUARE || phase == Phase.REVERSE;
    }

    private boolean validAimSettings() {
        return Double.isFinite(CAMERA_YAW_DEG) && Double.isFinite(CAMERA_PITCH_UP_DEG)
                && Double.isFinite(CAMERA_FORWARD_IN) && Double.isFinite(CAMERA_LEFT_IN)
                && HIVE_STANDOFF_IN >= 8 && HIVE_STANDOFF_IN <= 24
                && MAX_ALIGN_POWER >= 0.12 && MAX_ALIGN_POWER <= 0.55
                && MAX_REVERSE_POWER >= 0.12 && MAX_REVERSE_POWER <= 0.45
                && (HIVE_TAG_ID == -1 || cellForTag(HIVE_TAG_ID) >= 0);
    }

    private void updateAlignment(Pose2d pose) {
        if (!Double.isFinite(pose.position.x) || !Double.isFinite(pose.position.y)
                || !Double.isFinite(pose.heading.toDouble()) || !validAimSettings()) {
            cancelAlignment("Invalid odometry or alignment settings");
            return;
        }
        if (phase == Phase.ACQUIRE || phase == Phase.STAGE) {
            updateVisualStage(pose);
        } else if (phase == Phase.SQUARE) {
            updateSquare(pose);
        } else {
            updateOdometryMove(pose);
        }
    }

    private void updateVisualStage(Pose2d pose) {
        AprilTagDetection tag = pickTag();
        if (tag == null) {
            settledFrames = 0;
            consistentFrames = 0;
            if (phase == Phase.ACQUIRE && phaseTimer.seconds() >= LOCK_TIMEOUT_S) {
                beginFallbackSquare();
            } else if (phase == Phase.STAGE && tagTimer.seconds() >= TAG_LOST_TIMEOUT_S) {
                beginFallbackSquare();
            }
            return;
        }
        if (phase == Phase.ACQUIRE) {
            lockedCell = cellForTag(tag.id);
            tagTimer.reset();
            enterPhase(Phase.STAGE, "Centering and squaring to the Hive");
        } else if (phaseTimer.seconds() >= ALIGN_TIMEOUT_S) {
            cancelAlignment("Hive alignment timed out");
            return;
        }

        boolean newFrame = tag.frameAcquisitionNanoTime != lastFrameTime;
        if (newFrame) {
            lastFrameTime = tag.frameAcquisitionNanoTime;
            tagTimer.reset();
        }
        lastTagId = tag.id;

        AprilTagPoseRaw raw = tag.rawPose;
        double yaw = Math.toRadians(CAMERA_YAW_DEG);
        double pitch = Math.toRadians(CAMERA_PITCH_UP_DEG);
        // Move from the individual tag origin to the CELL opening origin using FIRST's
        // SDK 12 BIOBUZZ offsets, expressed in the same tag axes as SDK 11's raw pose.
        double tagRight = memberRightOffset(tag.id);
        double right = raw.x - (raw.R.get(0, 0) * tagRight
                + raw.R.get(0, 1) * 7.1874 - raw.R.get(0, 2) * 5.622);
        double down = raw.y - (raw.R.get(1, 0) * tagRight
                + raw.R.get(1, 1) * 7.1874 - raw.R.get(1, 2) * 5.622);
        double forward = raw.z - (raw.R.get(2, 0) * tagRight
                + raw.R.get(2, 1) * 7.1874 - raw.R.get(2, 2) * 5.622);
        double rightAxisForward = raw.R.get(2, 0) * Math.cos(pitch)
                + raw.R.get(1, 0) * Math.sin(pitch);
        double rightAxisRight = raw.R.get(0, 0);
        if (!Double.isFinite(right) || !Double.isFinite(down) || !Double.isFinite(forward)
                || !Double.isFinite(rightAxisForward) || !Double.isFinite(rightAxisRight)
                || Math.hypot(rightAxisForward, rightAxisRight) < 0.5) {
            cancelAlignment("Invalid Hive pose");
            return;
        }

        Vector2d cell = rotate(forward * Math.cos(pitch) + down * Math.sin(pitch),
                -right, yaw).plus(new Vector2d(CAMERA_FORWARD_IN, CAMERA_LEFT_IN));
        // Rotate the horizontal right axis 90 degrees CCW to point toward the Hive.
        double headingError = Math.atan2(rightAxisForward, rightAxisRight);
        double cellHeading = yaw + headingError;
        Vector2d inHiveAxes = rotate(cell.x, cell.y, -cellHeading);
        hiveDepth = inHiveAxes.x;
        stageLeftError = inHiveAxes.y;
        stageHeadingError = headingError;

        if (newFrame) {
            double robotHeading = pose.heading.toDouble();
            double fieldHeading = robotHeading + headingError;
            Vector2d fieldCenter = pose.position.plus(rotate(cell.x, cell.y, robotHeading));
            if (consistentFrames > 0 && (fieldCenter.minus(previousStableCenter).norm() > 2
                    || Math.abs(wrap(fieldHeading - previousStableHeading)) > STAGE_HEADING_TOLERANCE)) {
                consistentFrames = 0;
                settledFrames = 0;
            }
            previousStableCenter = fieldCenter;
            previousStableHeading = fieldHeading;
            if (++consistentFrames >= 3) {
                confirmedHiveHeading = fieldHeading;
                confirmedHiveCenter = fieldCenter;
                confirmedHiveCell = lockedCell;
                confirmedHiveTime = tag.frameAcquisitionNanoTime;
            }
        }

        if (Math.abs(stageLeftError) <= 0.85 && Math.abs(headingError) <= STAGE_HEADING_TOLERANCE) {
            if (newFrame && ++settledFrames >= 3) {
                beginSquare(confirmedHiveHeading, confirmedHiveCenter, "Squaring to the Hive before reverse");
            }
            return;
        }

        settledFrames = 0;
        double bearing = Math.toRadians(tag.ftcPose.bearing);
        // Keep the tag in view while strafing onto the cell's centerline.
        double turnError = Range.clip(headingError, bearing - MAX_TAG_OFF_AXIS, bearing + MAX_TAG_OFF_AXIS);
        driveTurn = turnPower(turnError, REVERSE_HEADING_TOLERANCE);
        if (Math.abs(headingError) < Math.toRadians(75)) {
            double strafe = axisPower(stageLeftError, 0.60, 0.040, MAX_ALIGN_POWER);
            Vector2d correction = rotate(0, strafe, cellHeading);
            driveForward = correction.x;
            driveLeft = correction.y;
        }
    }

    private AprilTagDetection pickTag() {
        AprilTagDetection best = null;
        int selectedCell = cellForTag(HIVE_TAG_ID);
        long now = System.nanoTime();
        for (AprilTagDetection tag : webcam.getDetectedTags()) {
            int cell = cellForTag(tag.id);
            double age = (now - tag.frameAcquisitionNanoTime) * 1e-9;
            if (cell < 0 || (selectedCell >= 0 && cell != selectedCell)
                    || (lockedCell >= 0 && cell != lockedCell)
                    || age < 0 || age > FRAME_MAX_AGE_S || tag.hamming != 0
                    || tag.rawPose == null || tag.ftcPose == null
                    || !Double.isFinite(tag.decisionMargin) || !Double.isFinite(tag.ftcPose.bearing)
                    || !Double.isFinite(tag.ftcPose.roll) || Math.abs(tag.ftcPose.roll) >= 90
                    || !(tag.rawPose.z > 0)) {
                continue;
            }
            if (best == null || tag.decisionMargin > best.decisionMargin) {
                best = tag;
            }
        }
        return best;
    }

    private static int cellForTag(int id) {
        return id >= AprilTagWebcam.FIRST_HIVE_ID && id <= AprilTagWebcam.LAST_HIVE_ID
                ? (id - AprilTagWebcam.FIRST_HIVE_ID) / 4 : -1;
    }

    private static double memberRightOffset(int id) {
        switch ((id - AprilTagWebcam.FIRST_HIVE_ID) % 4) {
            case 0: return -6.50;
            case 1: return -2.75;
            case 2: return 2.75;
            default: return 6.50;
        }
    }

    private void beginOdometryMove(Pose2d pose, Pose2d target, Phase next, String status) {
        moveStart = pose;
        moveTarget = target;
        bestMoveError = target.position.minus(pose.position).norm();
        progressTimer.reset();
        moveProgress = 0;
        enterPhase(next, status);
    }

    private void beginFallbackSquare() {
        int requestedCell = cellForTag(HIVE_TAG_ID);
        boolean sameCell = (requestedCell < 0 || requestedCell == confirmedHiveCell)
                && (lockedCell < 0 || lockedCell == confirmedHiveCell);
        if (sameCell && Double.isFinite(confirmedHiveHeading)) {
            double age = (System.nanoTime() - confirmedHiveTime) * 1e-9;
            Vector2d recentCenter = age >= 0 && age <= SAVED_RANGE_MAX_AGE_S ? confirmedHiveCenter : null;
            beginSquare(confirmedHiveHeading, recentCenter, "No tag. Squaring to last confirmed Hive heading.");
        } else {
            beginSquare(startHeading, null, "No tag. Squaring to START heading.");
        }
    }

    private void beginSquare(double heading, Vector2d hiveCenter, String status) {
        reverseHeading = heading;
        facingHiveHeading = reverseHeading + Math.toRadians(CAMERA_YAW_DEG);
        reverseHiveCenter = hiveCenter;
        enterPhase(Phase.SQUARE, status);
    }

    private void updateSquare(Pose2d pose) {
        reverseHeadingError = wrap(reverseHeading - pose.heading.toDouble());
        if (!Double.isFinite(reverseHeadingError) || phaseTimer.seconds() >= SQUARE_TIMEOUT_S) {
            cancelAlignment("Could not square up. Reverse canceled.");
            return;
        }
        if (Math.abs(reverseHeadingError) > REVERSE_HEADING_TOLERANCE) {
            settling = false;
            driveTurn = turnPower(reverseHeadingError, REVERSE_HEADING_TOLERANCE);
            return;
        }
        if (!settling) {
            settling = true;
            settleTimer.reset();
        }
        if (settleTimer.seconds() >= SQUARE_SETTLE_S) {
            reverseDistance = MIN_REVERSE_IN;
            hiveDepth = Double.NaN;
            if (reverseHiveCenter != null) {
                Vector2d cellOffset = reverseHiveCenter.minus(pose.position);
                hiveDepth = rotate(cellOffset.x, cellOffset.y, -facingHiveHeading).x;
                reverseDistance = Range.clip(HIVE_STANDOFF_IN - hiveDepth, MIN_REVERSE_IN, MAX_REVERSE_IN);
            }
            Vector2d retreat = rotate(-reverseDistance, 0, facingHiveHeading);
            beginOdometryMove(pose, new Pose2d(pose.position.plus(retreat), reverseHeading),
                    Phase.REVERSE, reverseHiveCenter == null ? "Backing away on saved heading" : "Backing away from Hive");
        }
    }

    private void updateOdometryMove(Pose2d pose) {
        Vector2d displacement = pose.position.minus(moveStart.position);
        Vector2d error = moveTarget.position.minus(pose.position);
        double distanceError = error.norm();
        double heading = pose.heading.toDouble();
        double headingError = wrap(moveTarget.heading.toDouble() - heading);
        double alongHive = displacement.x * Math.cos(facingHiveHeading)
                + displacement.y * Math.sin(facingHiveHeading);
        moveProgress = -alongHive;

        if (phaseTimer.seconds() >= ODOMETRY_TIMEOUT_S) {
            cancelAlignment("Odometry move timed out. Check the robot position.");
            return;
        }
        reverseHeadingError = headingError;
        if (Math.abs(headingError) > REVERSE_HEADING_TOLERANCE) {
            settling = false;
            progressTimer.reset();
            driveTurn = turnPower(headingError, REVERSE_HEADING_TOLERANCE);
            return;
        }
        if (distanceError <= 0.65) {
            if (!settling) {
                settling = true;
                settleTimer.reset();
            }
            if (settleTimer.seconds() >= 0.15) {
                enterPhase(Phase.READY, "Reverse complete. Operator hold right bumper to shoot.");
                gamepad1.rumble(250);
            }
            return;
        }

        if (settling || distanceError < bestMoveError - 0.20) {
            bestMoveError = distanceError;
            progressTimer.reset();
        }
        settling = false;
        if (progressTimer.seconds() >= STALL_TIMEOUT_S) {
            cancelAlignment("Odometry move stalled. Check the robot position.");
            return;
        }

        Vector2d robotError = rotate(error.x, error.y, -heading);
        driveForward = axisPower(robotError.x, 0.35, 0.044, MAX_REVERSE_POWER);
        driveLeft = axisPower(robotError.y, 0.35, 0.048, Math.min(MAX_REVERSE_POWER, 0.22));
        driveTurn = 2.0 * headingError;
    }

    private static Vector2d rotate(double forward, double left, double yaw) {
        double cos = Math.cos(yaw);
        double sin = Math.sin(yaw);
        return new Vector2d(cos * forward - sin * left, sin * forward + cos * left);
    }

    private static double axisPower(double error, double tolerance, double gain, double limit) {
        return Math.abs(error) <= tolerance ? 0
                : Math.copySign(Range.clip(Math.abs(error) * gain, 0.10, limit), error);
    }

    private static double turnPower(double error, double tolerance) {
        return Math.abs(error) <= tolerance ? 0
                : Math.copySign(Range.clip(1.7 * Math.abs(error), 0.08, 0.24), error);
    }

    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private void enterPhase(Phase next, String status) {
        phase = next;
        aimStatus = status;
        phaseTimer.reset();
        settling = false;
    }

    private void cancelAlignment(String status) {
        enterPhase(Phase.IDLE, status);
    }

    private void addTelemetry() {
        telemetry.addData("Webcam", webcam.getCameraStatus());
        telemetry.addData("Tags seen", webcam.getDetectedTags().size());
        for (AprilTagDetection tag : webcam.getDetectedTags()) {
            webcam.displayDetectionTelemetry(tag);
        }
        telemetry.addData("Alignment", aimStatus);
        if (lockedCell >= 0 && phase != Phase.IDLE) {
            int firstId = AprilTagWebcam.FIRST_HIVE_ID + 4 * lockedCell;
            telemetry.addData("Hive cell / latest ID", "%d–%d / %d", firstId, firstId + 3, lastTagId);
        }
        if (phase == Phase.STAGE) {
            telemetry.addData("Stage error", "left %+.1f in | turn %+.1f deg",
                    stageLeftError, Math.toDegrees(stageHeadingError));
        }
        if (Double.isFinite(hiveDepth)) {
            telemetry.addData("Hive depth (in)", "%.1f", hiveDepth);
        }
        if (phase == Phase.REVERSE || phase == Phase.READY) {
            telemetry.addData("Reverse progress (in)", "%.1f / %.1f", moveProgress, reverseDistance);
        }
        if (phase == Phase.SQUARE || phase == Phase.REVERSE) {
            telemetry.addData("Reverse heading error (deg)", "%+.1f", Math.toDegrees(reverseHeadingError));
        }
        telemetry.addData("Flywheel", "%.2f%s", shooter.getPower(),
                shooting ? (feeding ? " feeding" : " spinning up") : "");
        telemetry.addData("Intake / launcher", "%+.2f / %+.2f", intake.getPower(), launcher.getPower());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) {
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        }
        stopMechanisms();
        webcam.stop();
    }
}
