package org.firstinspires.ftc.teamcode.tests.tuning;

import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer.RobotMode;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem.DriveMode;
import org.firstinspires.ftc.LyonLib.utils.GamepadExEx;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Config
@TeleOp(group="DrivetrainTuning")
public class DrivetrainPIDTunning extends OpMode{
    RobotContainer robotContainer;
    DrivetrainSubsystem drivetrain;

    public static double Xtarget = 1.0;
    public static double Ytarget = 0.0;
    public static double Headingtarget = 0.0;

    @Override
    public void init()
    {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robotContainer = new RobotContainer(telemetry, new GamepadExEx(gamepad1), new GamepadExEx(gamepad2), RobotMode.AUTO_BLUE);
        robotContainer.initializeOnlyDrivetrain(hardwareMap);
        drivetrain = robotContainer.drivetrain;
    }

    @Override
    public void start()
    {
        robotContainer.start();
        drivetrain.setWantedMode(DriveMode.GO_TO_POSE);
        /*
        drivetrain.setTargetPose(new Pose2d(1.0,0.0,0.0));
        while()
         */
        
    }

    @Override
    public void stop()
    {
        robotContainer.end();
    }

    @Override
    public void loop()
    {
        robotContainer.periodic();

        if(gamepad1.triangle)
        {
            drivetrain.setTargetPose(new Pose2d(Xtarget,Ytarget,Headingtarget));
        }
        else if(gamepad1.cross)
        {
            drivetrain.setTargetPose(new Pose2d(0.0,0.0,0.0));
        }
        
        if(gamepad1.circle)
        {
        drivetrain.setWantedMode(DriveMode.GO_TO_POSE);
        }
        else if(gamepad1.square)
        {
        drivetrain.setWantedMode(DriveMode.DISABLE);
        }

        if(gamepad1.dpad_up)
        {
            drivetrain.UpdatePIDCoefs();
        }

        telemetry.addData("HasReachedTarget",drivetrain.isAtTarget());
    }
}
