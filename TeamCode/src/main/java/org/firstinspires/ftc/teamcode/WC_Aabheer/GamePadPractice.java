package org.firstinspires.ftc.teamcode.WC_Aabheer;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
@Disabled

public class GamePadPractice extends OpMode{
    @Override
    public void init(){
    }
    @Override
    public void loop(){

        double speedForward=-gamepad1.left_stick_y;
        double sumRearTrigger= gamepad1.left_trigger+gamepad1.right_trigger;

        telemetry.addData("x", gamepad1.left_stick_x);
        telemetry.addData("y", gamepad1.left_stick_y);
        telemetry.addData("x1", gamepad1.right_stick_x);
        telemetry.addData("x2", gamepad1.right_stick_y);
        telemetry.addData("a button", gamepad1.a);
        telemetry.addData("b button", gamepad1.b);
        telemetry.addData("Difference joystick", gamepad1.left_stick_x-gamepad1.right_stick_x);
        telemetry.addData("Sum trigger", sumRearTrigger);
    }
}
