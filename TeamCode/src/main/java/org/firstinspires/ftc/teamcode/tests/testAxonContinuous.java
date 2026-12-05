package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp 
public class testAxonContinuous extends OpMode{

    CRServo axon;

    @Override 
    public void init(){
        axon = hardwareMap.get(CRServo.class, "tourelle");
    }

    @Override 
    public void loop(){

        FtcDashboard.getInstance().getTelemetry().addData("aah", gamepad1.left_stick_x);

        axon.setPower(gamepad1.left_stick_x);

        if (gamepad1.left_bumper)
            {
                axon.setPower(1.0);
            }
        else
            {
                axon.setPower(0.0);
            }    
    }

}
