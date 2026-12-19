package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer.RobotMode;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainConstants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem.DriveMode;
import org.firstinspires.ftc.LyonLib.utils.GamepadExEx;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous
public class AdamInfernalSquare extends OpMode{
    RobotContainer robotContainer;
    DrivetrainSubsystem drivetrain;

    int step = 0;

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
        step = 1;
        drivetrain.setTargetPose(new Pose2d(1.5115+DrivetrainConstants.ROBOT_LENTGH/2.0,0.0,0.0));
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

        if(drivetrain.isAtTarget())
        {
            step++;
            switch(step)
            {
                case 5:
                    drivetrain.setTargetPose(new Pose2d(1.5115+DrivetrainConstants.ROBOT_LENTGH/2.0,0.0,0.0));
                    break;

                case 2:
                case 6:
                    drivetrain.setTargetPose(new Pose2d(1.5115+DrivetrainConstants.ROBOT_LENTGH/2,-3.018,0.0));
                    break;

                case 3:
                case 7:
                    drivetrain.setTargetPose(new Pose2d(-1.4865+DrivetrainConstants.ROBOT_LENTGH/2.0,-3.018,0.0));
                    break;

                case 4:
                case 8:
                    drivetrain.setTargetPose(new Pose2d(-1.4865+DrivetrainConstants.ROBOT_LENTGH/2.0,0.0,0.0));
                    break;

                case 9:
                    drivetrain.setTargetPose(new Pose2d(1.0,0,0.0));
                    break;

                case 10:
                    drivetrain.setWantedMode(DriveMode.DISABLE);
                    drivetrain.setTargetPose(new Pose2d(5553,23147,26796));
                    break;

                default:
                    throw new IllegalArgumentException(step+"th step unknown");
            }
        }
    }
}
