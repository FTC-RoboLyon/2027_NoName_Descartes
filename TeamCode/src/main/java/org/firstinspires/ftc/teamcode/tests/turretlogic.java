package org.firstinspires.ftc.teamcode.tests;


import org.firstinspires.ftc.teamcode.subsystems.turret.TurretIO;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooterParametersCalculator.ShooterParametersCalculator;
import org.firstinspires.ftc.LyonLib.control.ControlMode;
import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.utils.VoltageCompensator;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import android.R.string;


@TeleOp 
@Config 
public class turretlogic extends OpMode{

    TurretSubsystem turret;
    TurretIO turretIO;

    MultipleTelemetry telem;
    public static Pose2d posStart;
    VoltageCompensator voltageCompensator;

    @Override 
    public void init()
    {
        telem = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        turretIO = new TurretIO(hardwareMap);
        turretIO.reset();
        turret = new TurretSubsystem(hardwareMap, telem, turretIO, new ShooterParametersCalculator( ()-> posStart , telem)); 
        turret.setTurretManualVoltageSupplier(()-> gamepad1.right_trigger);
        turret.setTurretSuppliers( ()-> gamepad1.aWasPressed(), ()-> gamepad1.bWasPressed(), ()-> gamepad1.yWasPressed(), ()-> gamepad1.xWasPressed());
        turret.setControlMode(ControlMode.MANUAL_DUTY_CYCLE);

        voltageCompensator = new VoltageCompensator(hardwareMap);


    }


    @Override 
    public void loop()
    {
        turret.periodic();
        if (gamepad1.leftBumperWasPressed()) 
        {
            turret.setControlMode(ControlMode.MANUAL_DUTY_CYCLE);
        }


        if (gamepad1.rightBumperWasPressed())
        {
            turret.setControlMode(ControlMode.POSITION_DUTYCYCLE_PID);
        }

        if(gamepad1.dpadLeftWasPressed())
        {
            turret.setWantedState(TurretSubsystem.WantedState.STAND_BY);
        }
        if(gamepad1.dpadRightWasPressed())
        {
            turret.setWantedState(TurretSubsystem.WantedState.STOP);
        }
        if(gamepad1.dpadUpWasPressed())
        {
            turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
        }

        telem.addData("control mode: ", turret.getControlMode());
        
        telem.update();
    }
}