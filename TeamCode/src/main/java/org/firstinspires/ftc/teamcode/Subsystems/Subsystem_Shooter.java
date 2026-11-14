package org.firstinspires.ftc.teamcode.Subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Subsystem_Shooter {

    private final DcMotor shooter;

    public double SHOOTER_SHOOT_POWER = 0.55;
    public double SHOOTER_REST_POWER = 0.0;
    public double SHOOTER_REVERSE_POWER = -0.55;

    public double ShooterMotorTimer = 1.2;

    public Subsystem_Shooter(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotor.class, "Shooter");
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPower(double power) {
        shooter.setPower(power);
    }

    public double getPower() {
        return shooter.getPower();
    }

    // ==========================================
    // ROADRUNNER ACTIONS
    // ==========================================

    // SHOOT FORWARD
    public static class Shoot_Forward implements Action {
        private final DcMotor motor;
        private final double time;
        private final double power;
        private final double restPower;
        private ElapsedTime timer = null; // Lazy initialization

        public Shoot_Forward(Subsystem_Shooter shooterSubsystem) {
            this.motor = shooterSubsystem.shooter;
            this.time = shooterSubsystem.ShooterMotorTimer;
            this.power = shooterSubsystem.SHOOTER_SHOOT_POWER;
            this.restPower = shooterSubsystem.SHOOTER_REST_POWER;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (timer == null) {
                timer = new ElapsedTime(); // Starts counting right when the action executes
            }

            if (timer.seconds() < time) {
                motor.setPower(power);
                return true;
            } else {
                motor.setPower(restPower);
                return false;
            }
        }
    }

    // SHOOT IN REVERSE
    public static class Shoot_Reverse implements Action {
        private final DcMotor motor;
        private final double time;
        private final double power;
        private final double restPower;
        private ElapsedTime timer = null;

        public Shoot_Reverse(Subsystem_Shooter shooterSubsystem) {
            this.motor = shooterSubsystem.shooter;
            this.time = shooterSubsystem.ShooterMotorTimer;
            this.power = shooterSubsystem.SHOOTER_REVERSE_POWER;
            this.restPower = shooterSubsystem.SHOOTER_REST_POWER;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (timer == null) {
                timer = new ElapsedTime();
            }

            if (timer.seconds() < time) {
                motor.setPower(power);
                return true;
            } else {
                motor.setPower(restPower);
                return false;
            }
        }
    }

    // STOP SHOOTER
    public static class Shooter_Stop implements Action {
        private final DcMotor motor;
        private final double restPower;

        public Shooter_Stop(Subsystem_Shooter shooterSubsystem) {
            this.motor = shooterSubsystem.shooter;
            this.restPower = shooterSubsystem.SHOOTER_REST_POWER;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            motor.setPower(restPower);
            return false;
        }
    }
}