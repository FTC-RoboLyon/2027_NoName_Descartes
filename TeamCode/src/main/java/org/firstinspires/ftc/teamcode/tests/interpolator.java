package org.firstinspires.ftc.teamcode.tests;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.kinematics.Pose3d;
import org.firstinspires.ftc.LyonLib.localization.MecanumLocalizer;
import org.firstinspires.ftc.LyonLib.control.FeedForwardModel;
import org.firstinspires.ftc.LyonLib.control.PidRBL;
import org.firstinspires.ftc.LyonLib.drive.DriveIO;
import org.firstinspires.ftc.LyonLib.kinematics.MecanumKinematics;
import org.firstinspires.ftc.LyonLib.localization.RobotLocalizer;
import org.firstinspires.ftc.LyonLib.logging.WpilogFileLogger;
import org.firstinspires.ftc.LyonLib.utils.UtilsRBL;
import org.firstinspires.ftc.LyonLib.drive.MecanumDriveIO;
import org.firstinspires.ftc.teamcode.subsystems.Constants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.CRServoWheelIO;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DcMotorWheelIO;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainConstants;

import org.firstinspires.ftc.teamcode.subsystems.localization.OTOS;
import org.firstinspires.ftc.teamcode.subsystems.localization.OdometryWithPinpoint;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel.FlywheelIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Hood.HoodIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooterParametersCalculator.ShooterParametersCalculator;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretSubsystem;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.LyonLib.control.FeedForwardModel;
import org.firstinspires.ftc.LyonLib.control.PidRBL;
import org.firstinspires.ftc.LyonLib.utils.UtilsRBL;
import org.firstinspires.ftc.LyonLib.utils.VoltageCompensator;

@Config 
@TeleOp 
public class interpolator extends OpMode{


    private WpilogFileLogger logger = WpilogFileLogger.inDirectory("/sdcard/FIRST/RBLLogs");

    private PidRBL flywheelPID = new PidRBL(FlywheelConstants.FLYWHEEL_MOTOR_KP, FlywheelConstants.FLYWHEEL_MOTOR_KI, FlywheelConstants.FLYWHEEL_MOTOR_KD);
    private FeedForwardModel flywheelFeedForward = new FeedForwardModel(FlywheelConstants.FLYWHEEL_MOTOR_KS, FlywheelConstants.FLYWHEEL_MOTOR_KV, 0.0);

    public static DrivetrainSubsystem drivetrain;
//     ShooterParametersCalculator parametersCalculator;
    FlywheelIO flywheel;
    HoodIO hood;
    
    MultipleTelemetry telem;
    public static double flywheelTargetSpeed = 0.0;
    public static double hoodTargetAngle = 0.0;

    private VoltageCompensator voltageCompensator;



    @Override 
    public void init()
    {
        telem = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        drivetrain = new DrivetrainSubsystem(getDrivetrainIO(hardwareMap), getLocalizer(hardwareMap), new Pose2d(),logger ,telemetry);

        flywheel = new FlywheelIO(hardwareMap);
        hood = new HoodIO (hardwareMap);
        //parametersCalculator = new ShooterParametersCalculator(() -> drivetrain.getCurrentPose(), telem);
        //parametersCalculator.setTargetPos(new Pose3d(Constants.BLUE_FRAME_CENTRE_POS.exp(0.0,-Math.cos(Math.toRadians(30.0)),0.0),
                                                //     Constants.FRAME_HEIGHT+Math.sin(Math.toRadians(30.0)*Constants.CELL_HEIGHT),
                                                //     0.0,
                                                //     0.0));

        voltageCompensator = new VoltageCompensator(hardwareMap);
    }


    @Override 
    public void loop()
    {
        voltageCompensator.update();
        double voltage = VoltageCompensator.getVoltage();

        drivetrain.periodic();
        flywheel.update();
        hood.update();

        double flywheelSpeed = flywheel.getFlywheelVelocity();


        flywheelPID.setGains(FlywheelConstants.FLYWHEEL_MOTOR_KP, FlywheelConstants.FLYWHEEL_MOTOR_KI, FlywheelConstants.FLYWHEEL_MOTOR_KD);
        flywheelFeedForward.setGains(FlywheelConstants.FLYWHEEL_MOTOR_KS, FlywheelConstants.FLYWHEEL_MOTOR_KV, 0.0, null);

        double pidOutput = flywheelPID.calculate(flywheelTargetSpeed, flywheelSpeed);
        flywheel.applyPower(
                flywheelFeedForward.calculate(flywheelTargetSpeed)
                +pidOutput
                );

        
        hood.setPos(hoodTargetAngle);

        boolean isAtTargetSpeed = UtilsRBL.isInRange(flywheelSpeed, flywheelTargetSpeed, FlywheelConstants.FLYWHEEL_TOLERANCE);
        //isAtTargetAngle = UtilsRBL.isInRange(hood.getHoodAngle(), hoodTargetAngle, HOOD_TOLERANCE);


        telem.addData(" flywheel velocity in RPM", flywheelSpeed);
        telem.addLine();

        telem.addData("flywheel target speed", flywheelTargetSpeed);
        telem.addLine();

        telem.addData("hood Angle in Rad", hood.getHoodAngle());
        telem.addLine();

        //telemetry.addData("hood target Angle in Rad", hoodTargetAngle);
        //telemetry.addLine();

        //telemetry.addData("isAtTargetAngle", isAtTargetAngle);
        //telemetry.addLine();

        telem.addData("isAtTargetSpeed", isAtTargetSpeed);
        

        telem.update();
    }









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
                DrivetrainConstants.POD1_WHEEL_RADIUS, DrivetrainConstants.POD1_ENCODER_RESOLUTION, DrivetrainConstants.POD1_ENCODER_REVERSED, DrivetrainConstants.POD1_ENCODER_RESOLUTION);

        OdometryWithPinpoint.OdometryPod strafePod = new OdometryWithPinpoint.OdometryPod(
                DrivetrainConstants.POD2_OFFSETS.xMeters, DrivetrainConstants.POD2_OFFSETS.yMeters, DrivetrainConstants.POD2_OFFSETS.headingRadians,
                DrivetrainConstants.POD2_WHEEL_RADIUS, DrivetrainConstants.POD2_ENCODER_RESOLUTION, DrivetrainConstants.POD2_ENCODER_REVERSED, DrivetrainConstants.POD2_ENCODER_RESOLUTION);

        OdometryWithPinpoint odo = new OdometryWithPinpoint(
                hmap, "odoPinpoint", frontPod, strafePod, new Pose2d(0.01, 0.01, 1e-3),0.9997);

        OTOS otos = new OTOS(hmap, DrivetrainConstants.OTOS_NAME,
                0.0, 0.0, 0.0, new Pose2d(0.0,0.0,0.0),DrivetrainConstants.OTOS_ANGULAR_SCALAR, DrivetrainConstants.OTOS_LINEAR_SCALAR);

        MecanumLocalizer localizer = new MecanumLocalizer(logger);
        localizer.AddSensor(odo);
        localizer.AddSensor(otos);

        return localizer;
    }
}
