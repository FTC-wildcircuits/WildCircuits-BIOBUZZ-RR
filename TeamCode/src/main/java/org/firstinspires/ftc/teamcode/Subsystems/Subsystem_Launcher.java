package org.firstinspires.ftc.teamcode.Subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Subsystem_Launcher {

    private final CRServo launcher;

    public double LAUNCHER_IN_POWER = 1.0;
    public double LAUNCHER_REST_POWER = 0.0;
    public double LAUNCHER_REVERSE_POWER = -1.0;

    public Subsystem_Launcher(HardwareMap hardwareMap) {
        launcher = hardwareMap.get(CRServo.class, "Launcher");
        launcher.setDirection(CRServo.Direction.REVERSE);
    }

    public void setPower(double power) {
        launcher.setPower(power);
    }

    public double getPower() {
        return launcher.getPower();
    }

    // --- RoadRunner Actions ---

    public static class Launcher_Feed implements Action {
        private final CRServo servo;
        private final double power;

        public Launcher_Feed(Subsystem_Launcher launcherSubsystem) {
            this.servo = launcherSubsystem.launcher;
            this.power = launcherSubsystem.LAUNCHER_IN_POWER;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            servo.setPower(power);
            return false;
        }
    }

    public static class Launcher_Reverse implements Action {
        private final CRServo servo;
        private final double power;

        public Launcher_Reverse(Subsystem_Launcher launcherSubsystem) {
            this.servo = launcherSubsystem.launcher;
            this.power = launcherSubsystem.LAUNCHER_REVERSE_POWER;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            servo.setPower(power);
            return false;
        }
    }

    public static class Launcher_Stop implements Action {
        private final CRServo servo;
        private final double restPower;

        public Launcher_Stop(Subsystem_Launcher launcherSubsystem) {
            this.servo = launcherSubsystem.launcher;
            this.restPower = launcherSubsystem.LAUNCHER_REST_POWER;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            servo.setPower(restPower);
            return false;
        }
    }
}