package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Arrays;

public class Subsystem_AprilTags {

    private HuskyLens camera = null;
    private String visionStatus = "off";

    // HuskyLens settings & tunable constants
    private static final int HUSKY_WIDTH_PX = 320;
    public static double AIM_TARGET_PX = 160;
    public static double AIM_KP = 0.004;
    public static double AIM_KD = 0.06;
    public static double AIM_MIN_TURN = 0.065;
    public static double AIM_MAX_TURN = 0.23;
    public static double AIM_DIRECTION = 1.0;
    public static int AIM_CLUSTER_GAP_PX = 45;
    public static int AIM_MIN_ID = 0;
    public static int AIM_MAX_ID = Integer.MAX_VALUE;

    public static double AIM_BACKUP_IN = 4.0;
    public static double AIM_BACKUP_POWER = 0.18;
    public static double AIM_BACKUP_TIMEOUT_S = 1.25;

    public enum AimPhase {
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
    private double backupDistance = 0.0;
    private double aimForward = 0.0;
    private double aimTurn = 0.0;
    private double aimColumn = Double.NaN;
    private double aimErrorPx = Double.NaN;
    private boolean insideAimDeadband = false;
    private int centeredReads = 0;
    private int aimTagsSeen = 0;
    private int aimTagCount = 0;

    public Subsystem_AprilTags(HardwareMap hardwareMap) {
        try {
            camera = hardwareMap.get(HuskyLens.class, "huskylens");
            if (camera.knock()) {
                camera.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
                visionStatus = "connected";
            } else {
                camera = null;
                visionStatus = "no response - check wiring and I2C mode";
            }
        } catch (RuntimeException e) {
            camera = null;
            visionStatus = "check I2C device named huskylens";
        }
    }

    public boolean isConnected() {
        return camera != null;
    }

    public String getVisionStatus() {
        return visionStatus;
    }

    public AimPhase getAimPhase() {
        return aimPhase;
    }

    public double getAimForward() {
        return aimForward;
    }

    public double getAimTurn() {
        return aimTurn;
    }

    public double getAimErrorPx() {
        return aimErrorPx;
    }

    public int getAimTagsSeen() {
        return aimTagsSeen;
    }

    public int getAimTagCount() {
        return aimTagCount;
    }

    public double getBackupDistance() {
        return backupDistance;
    }

    public void abortAim(String reason) {
        aimPhase = AimPhase.ABORTED;
        visionStatus = reason + " - release aim bumper to retry";
    }

    /**
     * Reads the HuskyLens and returns the image column (0-319) of the hive's tag cluster, or NaN if no tag.
     */
    public double readHiveCenterPx() {
        if (camera == null) {
            visionStatus = "no HuskyLens";
            return Double.NaN;
        }

        HuskyLens.Block[] blocks;
        try {
            blocks = camera.blocks();
        } catch (RuntimeException e) {
            visionStatus = "HuskyLens read failed";
            return Double.NaN;
        }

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

    /**
     * Complete aiming and alignment state machine update.
     */
    public void updateAim(Pose2d pose, PoseVelocity2d velocity, Gamepad gamepad1, boolean isStopped) {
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
            visionStatus = camera == null ? "no HuskyLens" : "hold gamepad1 right bumper";
            return;
        }
        if (isStopped) {
            abortAim("stopped");
            return;
        }
        if (aimPhase == AimPhase.ABORTED) {
            return;
        }
        if (camera == null) {
            visionStatus = "no HuskyLens";
            return;
        }

        // Keep sampling while turning so a stale heading never drives the robot around.
        boolean newRead = aimLookTimer.seconds() >= 0.10; // AIM_LOOK_PERIOD_S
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

            if (readTime >= Math.max(0.35, 2 * 0.10) && aimPhase != AimPhase.SEARCHING) {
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
                    visionStatus = "looking for AprilTag";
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
        double exitTolerance = Math.max(10.0, 16.0); // AIM_TOLERANCE_PX, AIM_REAIM_PX

        if (aimPhase == AimPhase.READY) {
            if (errorMagnitude <= exitTolerance) {
                return;
            }
            aimPhase = AimPhase.VERIFYING;
            aimPhaseTimer.reset();
            centeredReads = 0;
        }

        double tolerance = insideAimDeadband ? exitTolerance : 10.0;
        insideAimDeadband = errorMagnitude <= tolerance;

        if (!insideAimDeadband) {
            centeredReads = 0;
            // A tag to the right requires a clockwise (negative Road Runner) turn.
            double direction = -Math.signum(AIM_DIRECTION * aimErrorPx);
            double power = Math.max(AIM_MIN_TURN, AIM_KP * errorMagnitude)
                    - AIM_KD * velocity.angVel * direction;
            aimTurn = direction * Range.clip(power, 0, AIM_MAX_TURN);
            visionStatus = "centering on hive";
            return;
        }

        visionStatus = aimPhase == AimPhase.VERIFYING ? "checking aim after backup" : "settling on tag";

        if (Math.abs(velocity.angVel) >= 0.20 || Math.hypot(velocity.linearVel.x, velocity.linearVel.y) >= 2.0) {
            centeredReads = 0;
        } else if (newRead && ++centeredReads >= 3) { // AIM_SETTLE_READS
            if (aimPhase == AimPhase.CENTERING && AIM_BACKUP_IN > 0) {
                backupStart = pose;
                aimPhase = AimPhase.BACKING_UP;
                aimPhaseTimer.reset();
                visionStatus = "backing up";
            } else {
                aimPhase = AimPhase.READY;
                visionStatus = "ready to shoot";
                gamepad1.rumble(250);
            }
        }
    }

    /**
     * Measures displacement along the robot's forward axis when the backup started.
     */
    private void updateBackup(Pose2d pose) {
        double heading = backupStart.heading.toDouble();
        double dx = pose.position.x - backupStart.position.x;
        double dy = pose.position.y - backupStart.position.y;
        backupDistance = -(dx * Math.cos(heading) + dy * Math.sin(heading));

        if (!Double.isFinite(backupDistance) || backupDistance < -0.5) {
            abortAim("backup odometry error");
        } else if (Math.abs(aimErrorPx) > 2 * Math.max(10.0, 16.0)) {
            abortAim("aim drifted during backup");
        } else if (backupDistance >= AIM_BACKUP_IN) {
            aimPhase = AimPhase.VERIFYING;
            aimPhaseTimer.reset();
            insideAimDeadband = false;
            centeredReads = 0;
            visionStatus = "checking aim after backup";
        } else if (aimPhaseTimer.seconds() >= AIM_BACKUP_TIMEOUT_S) {
            abortAim("backup timed out");
        } else {
            aimForward = -Range.clip(AIM_BACKUP_POWER, 0, 0.30);
        }
    }
}