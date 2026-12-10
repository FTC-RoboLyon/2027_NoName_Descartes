package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.LyonLib.drive.DriveIO;
import org.firstinspires.ftc.LyonLib.drive.MecanumDriveIO;
import org.firstinspires.ftc.LyonLib.kinematics.MecanumKinematics;
import org.firstinspires.ftc.LyonLib.localization.MecanumLocalizer;
import org.firstinspires.ftc.LyonLib.localization.RobotLocalizer;
import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer.RobotMode;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DcMotorWheelIO;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainConstants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem.DriveMode;
import org.firstinspires.ftc.teamcode.subsystems.localization.OTOS;
import org.firstinspires.ftc.teamcode.subsystems.localization.OdometryWithPinpoint;
import org.firstinspires.ftc.LyonLib.utils.GamepadExEx;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandScheduler;

@Autonomous
public class AdamInfernalSquare extends OpMode{
    RobotContainer robotContainer;
    DrivetrainSubsystem drivetrain;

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
            drivetrain.setTargetPose(new Pose2d(1.0,0.0,0.0));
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

    }

    // --- IO getters ---
    private DriveIO getDrivetrainIO(HardwareMap hmap)
    {
        MecanumKinematics kinematics = new MecanumKinematics(DrivetrainConstants.TRACK_WIDTH_METERS,
                                                            DrivetrainConstants.WHEEL_BASE_METERS);

        return new MecanumDriveIO(
                new DcMotorWheelIO(hmap, DrivetrainConstants.FRONT_LEFT_NAME, DrivetrainConstants.FRONT_LEFT_REVERSED),
                new DcMotorWheelIO(hmap, DrivetrainConstants.FRONT_RIGHT_NAME, DrivetrainConstants.FRONT_RIGHT_REVERSED),
                new DcMotorWheelIO(hmap, DrivetrainConstants.REAR_LEFT_NAME, DrivetrainConstants.REAR_LEFT_REVERSED),
                new DcMotorWheelIO(hmap, DrivetrainConstants.REAR_RIGHT_NAME, DrivetrainConstants.REAR_RIGHT_REVERSED),
                kinematics, DrivetrainConstants.MAX_WHEEL_SPEED_MPS);
    }

    private RobotLocalizer getLocalizer(HardwareMap hmap)
    {
        OdometryWithPinpoint.OdometryPod frontPod = new OdometryWithPinpoint.OdometryPod(
                DrivetrainConstants.POD1_OFFSETS.xMeters, DrivetrainConstants.POD1_OFFSETS.yMeters, DrivetrainConstants.POD1_OFFSETS.headingRadians,
                DrivetrainConstants.POD1_WHEEL_RADIUS, DrivetrainConstants.POD1_ENCODER_RESOLUTION, DrivetrainConstants.POD1_ENCODER_REVERSED);

        OdometryWithPinpoint.OdometryPod strafePod = new OdometryWithPinpoint.OdometryPod(
                DrivetrainConstants.POD2_OFFSETS.xMeters, DrivetrainConstants.POD2_OFFSETS.yMeters, DrivetrainConstants.POD2_OFFSETS.headingRadians,
                DrivetrainConstants.POD2_WHEEL_RADIUS, DrivetrainConstants.POD2_ENCODER_RESOLUTION, DrivetrainConstants.POD2_ENCODER_REVERSED);

        OdometryWithPinpoint odo = new OdometryWithPinpoint(
                hmap, "odoPinpoint", frontPod, strafePod, new Pose2d(0.01, 0.01, 1e-3),0.9997);

        OTOS otos = new OTOS(hmap, DrivetrainConstants.OTOS_NAME,
                0.0, 0.0, 0.0, new Pose2d(0.0,0.0,0.0),0.995);

        MecanumLocalizer localizer = new MecanumLocalizer();
        localizer.AddSensor(odo);
        localizer.AddSensor(otos);

        return localizer;
    }
}
