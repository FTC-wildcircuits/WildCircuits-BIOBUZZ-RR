package org.firstinspires.ftc.teamcode.WC_Aabheer;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

public class ServoTest {


    @TeleOp(name = "Servo B Test")
    public class ServoBTest extends LinearOpMode {
        @Override
        public void runOpMode() {
            // In Robot Configuration, name the servo on port 0 "servo0"
            Servo servo = hardwareMap.get(Servo.class, "servo0");

            waitForStart();

            while (opModeIsActive()) {
                servo.setPosition(gamepad1.b ? 1.0 : 0.0);
            }
        }
    }
}
