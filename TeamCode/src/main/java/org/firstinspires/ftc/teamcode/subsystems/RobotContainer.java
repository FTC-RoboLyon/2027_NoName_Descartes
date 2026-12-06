package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.button.Button;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.localization.MecanumLocalizer;
import org.firstinspires.ftc.LyonLib.utils.VoltageCompensator;
import org.firstinspires.ftc.LyonLib.utils.GamepadExEx;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.LyonLib.drive.DriveIO;
import org.firstinspires.ftc.LyonLib.kinematics.MecanumKinematics;
import org.firstinspires.ftc.LyonLib.localization.RobotLocalizer;
import org.firstinspires.ftc.LyonLib.logging.WpilogFileLogger;
import org.firstinspires.ftc.LyonLib.drive.MecanumDriveIO;

import org.firstinspires.ftc.teamcode.commands.drivetrain.ChangeHeadingTargetCmd;
import org.firstinspires.ftc.teamcode.commands.drivetrain.OverrideDrivetrainInputsCmd;
import org.firstinspires.ftc.teamcode.commands.superstructure.SetTargetSideCmd;
import org.firstinspires.ftc.teamcode.commands.superstructure.SetWantedSuperStateCmd;
import org.firstinspires.ftc.teamcode.commands.superstructure.StopSuperBackIntakeCmd;
import org.firstinspires.ftc.teamcode.commands.superstructure.StopSuperFrontIntakeCmd;
import org.firstinspires.ftc.teamcode.commands.superstructure.StopSuperShooterCmd;
import org.firstinspires.ftc.teamcode.subsystems.shooterParametersCalculator.ShooterParametersCalculator;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretIO;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel.FlywheelIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Hood.HoodIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;

import org.firstinspires.ftc.teamcode.subsystems.camera.CameraSubsystem;

import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DcMotorWheelIO;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem.DriveMode;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainConstants;

import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeIO;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;

import org.firstinspires.ftc.teamcode.subsystems.localization.OTOS;
import org.firstinspires.ftc.teamcode.subsystems.localization.OdometryWithPinpoint;

import org.firstinspires.ftc.teamcode.subsystems.feeder.FeederIO;
import org.firstinspires.ftc.teamcode.subsystems.feeder.FeederSubsystem;

import org.firstinspires.ftc.teamcode.subsystems.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.superstructure.Superstructure.TargetSide;


public class RobotContainer{
    public enum RobotMode
    {
        AUTO_RED,
        AUTO_BLUE,
        TELEOP_BLUE,
        TELEOP_RED
    }

    public enum GamePiece
    {
        POLLEN,
        RED_NECTAR,
        BLUE_NECTAR
    }

    private WpilogFileLogger logger = WpilogFileLogger.inDirectory("/sdcard/FIRST/RBLLogs");
    private RobotMode robotMode;
    private GamepadExEx AlexisGamepad, VictorGamepad;
    private Telemetry telemetry;

    public RobotContainer(Telemetry telemetry, GamepadExEx gamepad1, GamepadExEx gamepad2, RobotMode robotMode)
    {
        if (robotMode != RobotMode.TELEOP_BLUE && robotMode != RobotMode.TELEOP_RED)
        {
            throw new RuntimeException("Teleop RobotContainer constructor used with a auto RobotMode");
        }

        if (Constants.ROBOT_MODEL != Constants.RobotModel.COMPETITION)
        {
            telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        }

        this.robotMode = robotMode;

        AlexisGamepad = gamepad1;
        VictorGamepad = gamepad2;
        this.telemetry = telemetry;
    }

    public RobotContainer(Telemetry telemetry, RobotMode robotMode)
    {
        if (robotMode == RobotMode.TELEOP_BLUE || robotMode == RobotMode.TELEOP_RED)
        {
            throw new RuntimeException("Auto RobotContainer constructor used with a Teleop RobotMode");
        }

        if (Constants.ROBOT_MODEL != Constants.RobotModel.COMPETITION)
        {
            telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        }

        this.robotMode = robotMode;
        this.telemetry = telemetry;
    }

    public void initializeSubsystems(HardwareMap hmap)
    {
        shooterParametersCalculator = new ShooterParametersCalculator( ()-> drivetrain.getCurrentPose(), telemetry);

        shooter = new ShooterSubsystem(new HoodIO(hmap), new FlywheelIO(hmap, telemetry), shooterParametersCalculator, telemetry);
        // turret = new TurretSubsystem(new TurretIO(hmap), telemetry, shooterParametersCalculator);

        drivetrain = new DrivetrainSubsystem(getDrivetrainIO(hmap), getLocalizer(hmap), new Pose2d(),logger ,telemetry);

        intake = new IntakeSubsystem(new IntakeIO(hmap), telemetry);
        feeder = new FeederSubsystem(new FeederIO(hmap), telemetry);
        // turret = new TurretSubsystem(new TurretIO(hmap), telemetry, shooterParametersCalculator);
        shooter = new ShooterSubsystem(new HoodIO(hmap), new FlywheelIO(hmap, telemetry), shooterParametersCalculator, telemetry);

        // camera = new CameraSubsystem(hmap.get(Limelight3A.class, "cam_ille"), this, logger, shooterParametersCalculator.getShootParam());

        voltageCompensator = new VoltageCompensator(hmap);
        superstructure = new Superstructure(intake, feeder, shooter, shooterParametersCalculator, TargetSide.OPPOSITE_SIDE, robotMode, telemetry
        );

    }

    public void initializeOnlyDrivetrain(HardwareMap hmap)
    {
        voltageCompensator = new VoltageCompensator(hmap);

        drivetrain = new DrivetrainSubsystem(getDrivetrainIO(hmap), getLocalizer(hmap), new Pose2d(),logger ,telemetry);

        drivetrain.configureManualSuppliers(
            () -> -AlexisGamepad.getLeftY(),
            () -> -AlexisGamepad.getLeftX(),
            () -> -AlexisGamepad.getRightX() + AlexisGamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) - AlexisGamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER));

        Button PI2_CCW = new GamepadButton(AlexisGamepad,Constants.PI2_CCW_BUTTON)
                .whenPressed(new ChangeHeadingTargetCmd(drivetrain, Math.PI/2.0, true));

        Button PI2_CW = new GamepadButton(AlexisGamepad,Constants.PI2_CW_BUTTON)
                .whenPressed(new ChangeHeadingTargetCmd(drivetrain, -Math.PI/2.0, true));

        Button PI = new GamepadButton(AlexisGamepad,Constants.PI_BUTTON)
                .whenPressed(new ChangeHeadingTargetCmd(drivetrain, Math.PI, true));

        Button ZERO_HEADING = new GamepadButton(AlexisGamepad,Constants.ZERO_HEADING_BUTTON)
                .whenPressed(new ChangeHeadingTargetCmd(drivetrain, 0.0, false));

        Button RIGHT_DASH = new GamepadButton(AlexisGamepad, Constants.RIGHT_DASH_BUTTON)
                .whenPressed(new OverrideDrivetrainInputsCmd(drivetrain,0.0,-1.0,0.0)
                .interruptOn(()->(AlexisGamepad.wasJustPressed(Constants.LEFT_DASH_BUTTON) || !AlexisGamepad.getButton(Constants.RIGHT_DASH_BUTTON))));

        Button LEFT_DASH = new GamepadButton(AlexisGamepad, Constants.LEFT_DASH_BUTTON)
                .whenPressed(new OverrideDrivetrainInputsCmd(drivetrain,0.0,1.0,0.0)
                .interruptOn(()->(AlexisGamepad.wasJustPressed(Constants.RIGHT_DASH_BUTTON) || !AlexisGamepad.getButton(Constants.LEFT_DASH_BUTTON))));
    }

    // --- Command Based Structure ---
    public void init()
    {
        if (robotMode == RobotMode.TELEOP_BLUE || robotMode == RobotMode.TELEOP_RED)
        {
            BindCommands();
        }
        else
        {
            //TODO
        }
    }

    public void start()
    {
        shooter.reset();
        drivetrain.start();
        drivetrain.setWantedMode(DrivetrainSubsystem.DriveMode.FRICTION_NEGLECTED);
        superstructure.EnableSubsystems();
    }

    public void periodic()
    {
        CommandScheduler.getInstance().run();
        voltageCompensator.update();
        logger.flush();
    }

    public void end()
    {
        superstructure.DisableSubsystems();
        drivetrain.setWantedMode(DrivetrainSubsystem.DriveMode.DISABLE);

        resetCommands();
        logger.close();
    }

    public void resetCommands()
    {
        CommandScheduler.getInstance().reset();
        logger.close();
    }

    // --- Public Methods ---
    public Pose2d getRobotPose()
    {
        return drivetrain.getCurrentPose();
    }

    // --- Private methods ---
    private void BindCommands()
    {
            telemetry.addData("",VictorGamepad.getButton(GamepadKeys.Button.CROSS));
            telemetry.update();
        //--- Gamepad 1 ---
        //Manual suppliers
        drivetrain.configureManualSuppliers(
                () -> -AlexisGamepad.getLeftY(),
                () -> -AlexisGamepad.getLeftX(),
                () -> -AlexisGamepad.getRightX() + AlexisGamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) - AlexisGamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER));

        //Commands
        Button PI2_CCW = new GamepadButton(AlexisGamepad,Constants.PI2_CCW_BUTTON)
                .whenPressed(new ChangeHeadingTargetCmd(drivetrain, Math.PI/2.0, true));

        Button PI2_CW = new GamepadButton(AlexisGamepad,Constants.PI2_CW_BUTTON)
                .whenPressed(new ChangeHeadingTargetCmd(drivetrain, -Math.PI/2.0, true));

        Button PI = new GamepadButton(AlexisGamepad,Constants.PI_BUTTON)
                .whenPressed(new ChangeHeadingTargetCmd(drivetrain, Math.PI, true));

        Button ZERO_HEADING = new GamepadButton(AlexisGamepad,Constants.ZERO_HEADING_BUTTON)
                .whenPressed(new ChangeHeadingTargetCmd(drivetrain, 0.0, false));

        Button RIGHT_DASH = new GamepadButton(AlexisGamepad, Constants.RIGHT_DASH_BUTTON)
                .whenPressed(new OverrideDrivetrainInputsCmd(drivetrain,0.0,-1.0,0.0)
                .interruptOn(()->(AlexisGamepad.wasJustPressed(Constants.LEFT_DASH_BUTTON) || !AlexisGamepad.getButton(Constants.RIGHT_DASH_BUTTON))));

        Button LEFT_DASH = new GamepadButton(AlexisGamepad, Constants.LEFT_DASH_BUTTON)
                .whenPressed(new OverrideDrivetrainInputsCmd(drivetrain,0.0,1.0,0.0)
                .interruptOn(()->(AlexisGamepad.wasJustPressed(Constants.RIGHT_DASH_BUTTON) || !AlexisGamepad.getButton(Constants.LEFT_DASH_BUTTON))));

        //--- Gamepad 2 ---
        //Manual suppliers
            intake.ConfigureManualSupplier(()-> VictorGamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER)-VictorGamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER));
               
            shooter.setFlywheelManualVoltageSupplier(() -> VictorGamepad.getLeftY());
            shooter.setSuppliersManualSpeed(
                     ()-> VictorGamepad.wasJustPressed(GamepadKeys.Button.CROSS),
                     ()-> VictorGamepad.wasJustPressed(GamepadKeys.Button.CIRCLE),
                     ()-> VictorGamepad.wasJustPressed(GamepadKeys.Button.TRIANGLE),
                     ()-> VictorGamepad.wasJustPressed(GamepadKeys.Button.SQUARE));
        
        //Commands
            Trigger BACK_INTAKE = new Trigger(()->VictorGamepad.getAxisAsButton(Constants.BACK_INTAKE_BUTTON))
                                             .whenActive(new SetWantedSuperStateCmd(superstructure, Superstructure.WantedSuperState.BACK_INTAKE))
                                             .whenInactive(new StopSuperBackIntakeCmd(superstructure));

            Trigger FRONT_INTAKE = new Trigger(()->VictorGamepad.getAxisAsButton(Constants.FRONT_INTAKE_BUTTON))
                                             .whenActive(new SetWantedSuperStateCmd(superstructure, Superstructure.WantedSuperState.FRONT_INTAKE))
                                             .whenInactive(new StopSuperFrontIntakeCmd(superstructure));

            Button FEED = new GamepadButton(VictorGamepad, Constants.FEED_BUTTON)
                                .whenPressed(new SetWantedSuperStateCmd(superstructure, Superstructure.WantedSuperState.FEED_ALLIANCE_ZONE))
                                .whenReleased(new StopSuperShooterCmd(superstructure));
            Button SHOOT = new GamepadButton(VictorGamepad, Constants.SHOOT_BUTTON)
                                .whenPressed(new SetWantedSuperStateCmd(superstructure, Superstructure.WantedSuperState.SHOOT))
                                .whenReleased(new StopSuperShooterCmd(superstructure));
            Button PREPARE_FEED = new GamepadButton(VictorGamepad, Constants.PREPARE_FEED_BUTTON)
                                .whenPressed(new SetWantedSuperStateCmd(superstructure, Superstructure.WantedSuperState.PREPARE_FEED))
                                .whenReleased(new StopSuperShooterCmd(superstructure));
            Button PREPARE_SHOOT = new GamepadButton(VictorGamepad, Constants.PREPARE_SHOOT_BUTTON)
                                .whenPressed(new SetWantedSuperStateCmd(superstructure, Superstructure.WantedSuperState.PREPARE_SHOOT))
                                .whenReleased(new StopSuperShooterCmd(superstructure));

            if(robotMode == RobotMode.TELEOP_BLUE)
            {
                Button LEFT_ZONE = new GamepadButton(VictorGamepad, Constants.LEFT_ZONE_BUTTON)
                                .whenPressed(new SetTargetSideCmd(superstructure, Superstructure.TargetSide.AUDIENCE_SIDE));

                Button RIGHT_ZONE = new GamepadButton(VictorGamepad, Constants.RIGHT_ZONE_BUTTON)
                                .whenPressed(new SetTargetSideCmd(superstructure, Superstructure.TargetSide.OPPOSITE_SIDE));
            }
            else if(robotMode == RobotMode.TELEOP_BLUE)
            {
                Button LEFT_ZONE = new GamepadButton(VictorGamepad, Constants.LEFT_ZONE_BUTTON)
                                .whenPressed(new SetTargetSideCmd(superstructure, Superstructure.TargetSide.OPPOSITE_SIDE));

                Button RIGHT_ZONE = new GamepadButton(VictorGamepad, Constants.RIGHT_ZONE_BUTTON)
                                .whenPressed(new SetTargetSideCmd(superstructure, Superstructure.TargetSide.AUDIENCE_SIDE));
            }

            Button TOGGLE_INTAKE_MODE = new GamepadButton(VictorGamepad, Constants.TOGGLE_INTAKE_MODE_BUTTON).whenPressed(()->{superstructure.ToggleIntakeControlMode();});
            Button TOGGLE_SHOOTER_MODE = new GamepadButton(VictorGamepad, Constants.TOGGLE_SHOOTER_MODE_BUTTON).whenPressed(()->{superstructure.ToggleShooterControlMode();});
            Button TOGGLE_FEEDER_MODE = new GamepadButton(VictorGamepad, Constants.TOGGLE_FEEDER_MODE_BUTTON).whenPressed(()->{superstructure.ToggleFeederControlMode();});
    }

    // --- Subsystems ---
    public static DrivetrainSubsystem drivetrain;
    public static Superstructure superstructure;
    public static ShooterParametersCalculator shooterParametersCalculator;

    public static IntakeSubsystem intake;
    public static FeederSubsystem feeder;
    // public static TurretSubsystem turret;
    public static ShooterSubsystem shooter;

    public static VoltageCompensator voltageCompensator;
    // public static CameraSubsystem camera;

    // --- Subsystems states changers ---
    public void setDriveMode(DriveMode DriveMode)
    {
        drivetrain.setWantedMode(DriveMode);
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

        MecanumLocalizer localizer = new MecanumLocalizer(logger);
        localizer.AddSensor(odo);
        localizer.AddSensor(otos);

        return localizer;
    }
}
