package org.firstinspires.ftc.teamcode.subsystems.superstructure;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.LyonLib.control.ControlMode;
import org.firstinspires.ftc.LyonLib.kinematics.Pose3d;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.IntakeConstants;

import org.firstinspires.ftc.teamcode.subsystems.feeder.FeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.feeder.FeederConstants;

// import org.firstinspires.ftc.teamcode.subsystems.turret.TurretSubsystem;
// import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;

import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Hood.HoodConstants;
import org.firstinspires.ftc.teamcode.subsystems.Constants;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer.RobotMode;
import org.firstinspires.ftc.teamcode.subsystems.shooterParametersCalculator.ShooterParametersCalculator;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel.FlywheelConstants;
public class Superstructure extends SubsystemBase{
    public enum WantedSuperState
    {
        STAND_BY,
        //Basic states
        FRONT_INTAKE,
        BACK_INTAKE,
        DOUBLE_INTAKE,
        SHOOT,
        FEED_ALLIANCE_ZONE,
        //Prepare states
        PREPARE_SHOOT,
        PREPARE_FEED,
        //Combined states
        SHOOT_FRONT_INTAKING,
        SHOOT_BACK_INTAKING,
        SHOOT_DOUBLE_INTAKING,

        FEED_FRONT_INTAKING,
        FEED_BACK_INTAKING,
        FEED_DOUBLE_INTAKING,

        PREPARE_SHOOT_FRONT_INTAKING,
        PREPARE_SHOOT_BACK_INTAKING,
        PREPARE_SHOOT_DOUBLE_INTAKING,
        //Optional test TODO
        // POLINIZE_FLOWERS,
        // PREPARE_FEED_WITH_INTAKE,
        // DEPOLINIZE_FLOWERS
    }
    
    public enum SystemSuperState
    {
        IDLE,
        //Steady States
        FRONT_INTAKING,
        BACK_INTAKING,
        DOUBLE_INTAKING,

        SHOOTING,
        FEEDING,

        SHOOTING_WHILE_FRONT_INTAKING,
        SHOOTING_WHILE_BACK_INTAKING,
        SHOOTING_WHILE_DOUBLE_INTAKING,

        FEEDING_WHILE_FRONT_INTAKING,
        FEEDING_WHILE_BACK_INTAKING,
        FEEDING_WHILE_DOUBLE_INTAKING,
        //Transition States
        PREPARING_SHOOT,
        PREPARING_FEED,

        PREPARING_SHOOT_WHILE_FRONT_INTAKING,
        PREPARING_SHOOT_WHILE_BACK_INTAKING,
        PREPARING_SHOOT_WHILE_DOUBLE_INTAKING,

        PREPARING_FEED_WHILE_FRONT_INTAKING,
        PREPARING_FEED_WHILE_BACK_INTAKING,
        PREPARING_FEED_WHILE_DOUBLE_INTAKING,
    }

    public enum TargetSide
    {
        AUDIENCE_SIDE,
        OPPOSITE_SIDE
    }

    private WantedSuperState wantedSuperState = WantedSuperState.STAND_BY;
    private SystemSuperState systemSuperState = SystemSuperState.IDLE;
    private TargetSide targetSide;
    private RobotMode robotMode;

    private IntakeSubsystem intake;
    private FeederSubsystem feeder;
    // private TurretSubsystem turret;
    private ShooterSubsystem shooter;

    private ShooterParametersCalculator shootParamsCalculator;
    private ShooterParametersCalculator.ShootParameters shootParams;

    private boolean shooterInClosedLoop = false;

    private Telemetry telemetry;

    public void SetWantedSuperState(WantedSuperState wantedSuperState)
    {
        this.wantedSuperState = wantedSuperState;
        //TODO :Combined States
    }

    public void SetTargetSide(TargetSide targetSide)
    {
        this.targetSide = targetSide;
    }

    public SystemSuperState GetSystemSuperState()
    {
        return systemSuperState;
    }

    public WantedSuperState GetWantedSuperState()
    {
        return wantedSuperState;
    }

    public Superstructure(IntakeSubsystem intake,
                          FeederSubsystem feeder,
                        //   TurretSubsystem turret,
                          ShooterSubsystem shooter,
                          ShooterParametersCalculator shootParamsCalculator,
                          TargetSide initTargetSide,
                          RobotMode robotMode,
                          Telemetry telemetry)
    {
        this.intake = intake;
        this.feeder = feeder;
        // this.turret = turret;
        this.shooter = shooter;
        this.shootParamsCalculator = shootParamsCalculator;
        this.targetSide = initTargetSide;
        this.robotMode = robotMode;
        this.telemetry = telemetry;
        shootParams = shootParamsCalculator.getShootParam();
    }

    // --- Subsystems Control Mode ---

    public void EnableSubsystems()
    {
        intake.SetControlMode(IntakeConstants.MainControlMode);
        feeder.SetControlMode(FeederConstants.MainControlMode);
        //turret.SetControlMode(TurretConstants.MainControlMode);
        shooter.setFlywheelControlMode(FlywheelConstants.MainConntrolMode);
        shooter.setHoodControlMode(HoodConstants.MainConntrolMode);
        shooterInClosedLoop = false;
    }

    public void DisableSubsystems()
    {
        intake.SetControlMode(ControlMode.DISABLED);
        feeder.SetControlMode(ControlMode.DISABLED);
        //turret.SetControlMode(ControlMode.DISABLED);
        shooter.setFlywheelControlMode(ControlMode.DISABLED);
        shooter.setHoodControlMode(ControlMode.DISABLED);
    }

    //TODO : Toggle Control Mode fucntions
    public void ToggleIntakeControlMode()
    {
        intake.ToggleControlMode();
    }

    public void ToggleFeederControlMode()
    {
        feeder.ToggleControlMode();
    }

    public void ToggleShooterControlMode()
    {
        shooter.ToggleHoodControlMode();
        shooter.ToggleFlywheelControlMode();
        shooterInClosedLoop = !shooterInClosedLoop;
    }

    public void ToggleTurretControlMode()
    {
        // turret.ToggleControlMode();
    }

    @Override 
    public void periodic()
    {
        RunSuperStateMachine();

        if(IsRobotGoingToShoot())
        {
            if(robotMode == RobotMode.AUTO_BLUE || robotMode == RobotMode.TELEOP_BLUE)
            {
                if(targetSide == TargetSide.AUDIENCE_SIDE)
                {
                    shootParams.targetPosField = new Pose3d(Constants.BLUE_FRAME_CENTRE_POS.exp(0.0,-Math.cos(Math.toRadians(30.0)),0.0),
                                                                                      Constants.FRAME_HEIGHT+Math.sin(Math.toRadians(30.0)*Constants.CELL_HEIGHT),0.0,0.0);
                }
                else
                {
                    shootParams.targetPosField = new Pose3d(Constants.BLUE_FRAME_CENTRE_POS.exp(0.0,Math.cos(Math.toRadians(30.0)),0.0),
                                                                                      Constants.FRAME_HEIGHT+Math.sin(Math.toRadians(30.0)*Constants.CELL_HEIGHT),0.0,0.0);
                }
            }
            else
            {
                if(targetSide == TargetSide.AUDIENCE_SIDE)
                {
                    shootParams.targetPosField = new Pose3d(Constants.RED_FRAME_CENTRE_POS.exp(0.0,-Math.cos(Math.toRadians(30.0)),0.0),
                                                                                      Constants.FRAME_HEIGHT+Math.sin(Math.toRadians(30.0)*Constants.CELL_HEIGHT),0.0,0.0);
                }
                else
                {
                    shootParams.targetPosField = new Pose3d(Constants.RED_FRAME_CENTRE_POS.exp(0.0,Math.cos(Math.toRadians(30.0)),0.0),
                                                                                      Constants.FRAME_HEIGHT+Math.sin(Math.toRadians(30.0)*Constants.CELL_HEIGHT),0.0,0.0);
                }
            }
        }
        else if(IsRobotGoingToFeed())
        {
            if(robotMode == RobotMode.AUTO_BLUE || robotMode == RobotMode.TELEOP_BLUE)
            {
                if(targetSide == TargetSide.AUDIENCE_SIDE)
                {
                    shootParams.targetPosField = new Pose3d(Constants.FIELD_LENGTH*0.75, Constants.FIELD_LENGTH/4.0, 
                                                                                      0.0, 0.0, 0.0, 0.0);
                }
                else
                {
                    shootParams.targetPosField = new Pose3d(Constants.FIELD_LENGTH*0.75, Constants.FIELD_LENGTH*0.75, 
                                                                                      0.0, 0.0, 0.0, 0.0);
                }
            }
            else
            {
                if(targetSide == TargetSide.AUDIENCE_SIDE)
                {
                    shootParams.targetPosField = new Pose3d(Constants.FIELD_LENGTH*0.75, Constants.FIELD_LENGTH/4.0, 
                                                                                      0.0, 0.0, 0.0, 0.0);
                }
                else
                {
                    shootParams.targetPosField = new Pose3d(Constants.FIELD_LENGTH*0.75, Constants.FIELD_LENGTH*0.75, 
                                                                                      0.0, 0.0, 0.0, 0.0);
                }
            }
        }

        shootParamsCalculator.update();

        switch(systemSuperState)
        {
            case IDLE:
                intake.SetWantedState(IntakeSubsystem.WantedState.STAND_BY);
                feeder.SetWantedState(FeederSubsystem.WantedState.STAND_BY);
                // turret.setWantedState(TurretSubsystem.WantedState.STAND_BY);
                shooter.setWantedState(ShooterSubsystem.WantedState.STAND_BY);
                break;

            case FRONT_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.FRONT_INTAKE);
                feeder.SetWantedState(FeederSubsystem.WantedState.STAND_BY);
                // turret.setWantedState(TurretSubsystem.WantedState.STAND_BY);
                shooter.setWantedState(ShooterSubsystem.WantedState.STAND_BY);
                break;

            case BACK_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.BACK_INTAKE);
                feeder.SetWantedState(FeederSubsystem.WantedState.STAND_BY);
                // turret.setWantedState(TurretSubsystem.WantedState.STAND_BY);
                shooter.setWantedState(ShooterSubsystem.WantedState.STAND_BY);
                break;

            case DOUBLE_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.CRAZY_INTAKING);
                feeder.SetWantedState(FeederSubsystem.WantedState.STAND_BY);
                // turret.setWantedState(TurretSubsystem.WantedState.STAND_BY);
                shooter.setWantedState(ShooterSubsystem.WantedState.STAND_BY);
                break;

            case SHOOTING:
            case FEEDING:
                intake.SetWantedState(IntakeSubsystem.WantedState.STAND_BY);
                feeder.SetWantedState(FeederSubsystem.WantedState.FEED);
                // turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
                shooter.setWantedState(ShooterSubsystem.WantedState.SHOOT_TO_TARGET);
                break;

            case SHOOTING_WHILE_BACK_INTAKING:
            case FEEDING_WHILE_BACK_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.BACK_INTAKE);
                feeder.SetWantedState(FeederSubsystem.WantedState.FEED);
                // turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
                shooter.setWantedState(ShooterSubsystem.WantedState.SHOOT_TO_TARGET);
                break;

            case SHOOTING_WHILE_FRONT_INTAKING:
            case FEEDING_WHILE_FRONT_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.FRONT_INTAKE);
                feeder.SetWantedState(FeederSubsystem.WantedState.FEED);
                // turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
                shooter.setWantedState(ShooterSubsystem.WantedState.SHOOT_TO_TARGET);
                break;

            case SHOOTING_WHILE_DOUBLE_INTAKING:
            case FEEDING_WHILE_DOUBLE_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.CRAZY_INTAKING);
                feeder.SetWantedState(FeederSubsystem.WantedState.FEED);
                // turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
                shooter.setWantedState(ShooterSubsystem.WantedState.SHOOT_TO_TARGET);
                break;

            case PREPARING_SHOOT:
            case PREPARING_FEED:
                intake.SetWantedState(IntakeSubsystem.WantedState.STAND_BY);
                feeder.SetWantedState(FeederSubsystem.WantedState.STAND_BY);
                // turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
                shooter.setWantedState(ShooterSubsystem.WantedState.SHOOT_TO_TARGET);
                break;

            case PREPARING_SHOOT_WHILE_BACK_INTAKING:
            case PREPARING_FEED_WHILE_BACK_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.BACK_INTAKE);
                feeder.SetWantedState(FeederSubsystem.WantedState.STAND_BY);
                // turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
                shooter.setWantedState(ShooterSubsystem.WantedState.SHOOT_TO_TARGET);
                break;

            case PREPARING_SHOOT_WHILE_FRONT_INTAKING:
            case PREPARING_FEED_WHILE_FRONT_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.FRONT_INTAKE);
                feeder.SetWantedState(FeederSubsystem.WantedState.STAND_BY);
                // turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
                shooter.setWantedState(ShooterSubsystem.WantedState.SHOOT_TO_TARGET);
                break;

            case PREPARING_SHOOT_WHILE_DOUBLE_INTAKING:
            case PREPARING_FEED_WHILE_DOUBLE_INTAKING:
                intake.SetWantedState(IntakeSubsystem.WantedState.FRONT_INTAKE);
                feeder.SetWantedState(FeederSubsystem.WantedState.STAND_BY);
                // turret.setWantedState(TurretSubsystem.WantedState.TRACK_TARGET_POS);
                shooter.setWantedState(ShooterSubsystem.WantedState.SHOOT_TO_TARGET);
                break;
        }

        telemetry.addLine("--- Superstructure ---");
        telemetry.addData("WantedSuperstate", wantedSuperState);
        telemetry.addData("SystemSuperState", systemSuperState);
        telemetry.addLine();
        telemetry.addData("TargetPose", shootParams.targetPosField.toPose2d().toString());
    }


    // --- private methods ---

    private void RunSuperStateMachine()
    {
        switch(wantedSuperState)
        {
            case STAND_BY:
                systemSuperState = SystemSuperState.IDLE;
                break;

            case FRONT_INTAKE:
                systemSuperState = SystemSuperState.FRONT_INTAKING;
                break;

            case BACK_INTAKE:
                systemSuperState = SystemSuperState.BACK_INTAKING;
                break;

            case DOUBLE_INTAKE:
                systemSuperState = SystemSuperState.DOUBLE_INTAKING;
                break;

            case SHOOT:
                if(systemSuperState != SystemSuperState.SHOOTING)
                {
                    systemSuperState = SystemSuperState.PREPARING_SHOOT;
                }
                break;

            case FEED_ALLIANCE_ZONE:
                if(systemSuperState != SystemSuperState.FEEDING)
                {
                    systemSuperState = SystemSuperState.PREPARING_FEED;
                }
                break;

            case PREPARE_SHOOT:
                systemSuperState = SystemSuperState.PREPARING_SHOOT;
                break;

            case PREPARE_FEED:    
                systemSuperState = SystemSuperState.PREPARING_FEED;
                break;

            case SHOOT_FRONT_INTAKING:
                if(systemSuperState != SystemSuperState.SHOOTING_WHILE_FRONT_INTAKING)
                {
                    systemSuperState = SystemSuperState.PREPARING_SHOOT_WHILE_FRONT_INTAKING;
                }
                break;

            case SHOOT_BACK_INTAKING:
                if(systemSuperState != SystemSuperState.SHOOTING_WHILE_BACK_INTAKING)
                {
                    systemSuperState = SystemSuperState.PREPARING_SHOOT_WHILE_BACK_INTAKING;
                }
                break;

            case SHOOT_DOUBLE_INTAKING:
                if(systemSuperState != SystemSuperState.SHOOTING_WHILE_DOUBLE_INTAKING)
                {
                    systemSuperState = SystemSuperState.PREPARING_SHOOT_WHILE_DOUBLE_INTAKING;
                }
                break;

            case FEED_FRONT_INTAKING:
                if(systemSuperState != SystemSuperState.FEEDING_WHILE_FRONT_INTAKING)
                {
                    systemSuperState = SystemSuperState.PREPARING_FEED_WHILE_FRONT_INTAKING;
                }
                break;

            case FEED_BACK_INTAKING:
                if(systemSuperState != SystemSuperState.FEEDING_WHILE_BACK_INTAKING)
                {
                    systemSuperState = SystemSuperState.PREPARING_FEED_WHILE_BACK_INTAKING;
                }
                break;

            case FEED_DOUBLE_INTAKING:
                if(systemSuperState != SystemSuperState.FEEDING_WHILE_DOUBLE_INTAKING)
                {
                    systemSuperState = SystemSuperState.PREPARING_FEED_WHILE_DOUBLE_INTAKING;
                }
                break;

            case PREPARE_SHOOT_FRONT_INTAKING:
                systemSuperState = SystemSuperState.PREPARING_SHOOT_WHILE_FRONT_INTAKING;
                break;

            case PREPARE_SHOOT_BACK_INTAKING:
                systemSuperState = SystemSuperState.PREPARING_SHOOT_WHILE_BACK_INTAKING;
                break;

            case PREPARE_SHOOT_DOUBLE_INTAKING:
                systemSuperState = SystemSuperState.PREPARING_SHOOT_WHILE_DOUBLE_INTAKING;
                break;

            default:
                throw new IllegalStateException("The robot can't be sth he don't know (problem in Superstructure)");
        }

        switch(systemSuperState)
        {
            case IDLE:
            case FRONT_INTAKING:
            case BACK_INTAKING:
            case DOUBLE_INTAKING:
            case SHOOTING:
            case FEEDING:
            case SHOOTING_WHILE_FRONT_INTAKING:
            case SHOOTING_WHILE_BACK_INTAKING:
            case SHOOTING_WHILE_DOUBLE_INTAKING:
            case FEEDING_WHILE_FRONT_INTAKING:
            case FEEDING_WHILE_BACK_INTAKING:
            case FEEDING_WHILE_DOUBLE_INTAKING:
                break;

            case PREPARING_SHOOT:
                if((shooter.getSystemState() == ShooterSubsystem.SystemState.READY_TO_SHOOT_TARGET || !shooterInClosedLoop)
                    // && turret.getSystemState() == TurretSubsystem.SystemState.LOOKING_AT_TARGET
                    && wantedSuperState == WantedSuperState.SHOOT)
                    {
                        systemSuperState = SystemSuperState.SHOOTING;
                    }
                break;

            case PREPARING_FEED: 
                if((shooter.getSystemState() == ShooterSubsystem.SystemState.READY_TO_SHOOT_TARGET  || !shooterInClosedLoop)
                    // && turret.getSystemState() == TurretSubsystem.SystemState.LOOKING_AT_TARGET
                    && wantedSuperState == WantedSuperState.FEED_ALLIANCE_ZONE)
                    {
                        systemSuperState = SystemSuperState.FEEDING;
                    }
                break;

            case PREPARING_SHOOT_WHILE_FRONT_INTAKING:
                if((shooter.getSystemState() == ShooterSubsystem.SystemState.READY_TO_SHOOT_TARGET || !shooterInClosedLoop)
                    // && turret.getSystemState() == TurretSubsystem.SystemState.LOOKING_AT_TARGET
                    && wantedSuperState == WantedSuperState.SHOOT_FRONT_INTAKING)
                    {
                        systemSuperState = SystemSuperState.SHOOTING_WHILE_FRONT_INTAKING;
                    }
                break;

            case PREPARING_SHOOT_WHILE_BACK_INTAKING:
                if((shooter.getSystemState() == ShooterSubsystem.SystemState.READY_TO_SHOOT_TARGET || !shooterInClosedLoop)
                    // && turret.getSystemState() == TurretSubsystem.SystemState.LOOKING_AT_TARGET
                    && wantedSuperState == WantedSuperState.SHOOT_BACK_INTAKING)
                    {
                        systemSuperState = SystemSuperState.SHOOTING_WHILE_BACK_INTAKING;
                    }
                break;

            case PREPARING_SHOOT_WHILE_DOUBLE_INTAKING:
                if((shooter.getSystemState() == ShooterSubsystem.SystemState.READY_TO_SHOOT_TARGET  || !shooterInClosedLoop)
                    // && turret.getSystemState() == TurretSubsystem.SystemState.LOOKING_AT_TARGET
                    && wantedSuperState == WantedSuperState.SHOOT_DOUBLE_INTAKING)
                    {
                        systemSuperState = SystemSuperState.SHOOTING_WHILE_DOUBLE_INTAKING;
                    }
                break;

            case PREPARING_FEED_WHILE_FRONT_INTAKING:
                if((shooter.getSystemState() == ShooterSubsystem.SystemState.READY_TO_SHOOT_TARGET || !shooterInClosedLoop)
                    // && turret.getSystemState() == TurretSubsystem.SystemState.LOOKING_AT_TARGET
                    && wantedSuperState == WantedSuperState.FEED_FRONT_INTAKING)
                    {
                        systemSuperState = SystemSuperState.FEEDING_WHILE_FRONT_INTAKING;
                    }
                break;

            case PREPARING_FEED_WHILE_BACK_INTAKING:
                if((shooter.getSystemState() == ShooterSubsystem.SystemState.READY_TO_SHOOT_TARGET || !shooterInClosedLoop)
                    // && turret.getSystemState() == TurretSubsystem.SystemState.LOOKING_AT_TARGET
                    && wantedSuperState == WantedSuperState.FEED_BACK_INTAKING)
                    {
                        systemSuperState = SystemSuperState.FEEDING_WHILE_BACK_INTAKING;
                    }
                break;

            case PREPARING_FEED_WHILE_DOUBLE_INTAKING:
                if((shooter.getSystemState() == ShooterSubsystem.SystemState.READY_TO_SHOOT_TARGET || !shooterInClosedLoop)
                    // && turret.getSystemState() == TurretSubsystem.SystemState.LOOKING_AT_TARGET
                    && wantedSuperState == WantedSuperState.FEED_DOUBLE_INTAKING)
                    {
                        systemSuperState = SystemSuperState.FEEDING_WHILE_DOUBLE_INTAKING;
                    }
                break;

            default:
                throw new IllegalStateException("Superstructure doesn't understand its own state");
        }
    }

    private boolean IsRobotGoingToShoot()
    {
        return systemSuperState == SystemSuperState.SHOOTING
                || systemSuperState == SystemSuperState.PREPARING_SHOOT
                || systemSuperState == SystemSuperState.SHOOTING_WHILE_BACK_INTAKING
                || systemSuperState == SystemSuperState.SHOOTING_WHILE_FRONT_INTAKING
                || systemSuperState == SystemSuperState.SHOOTING_WHILE_DOUBLE_INTAKING
                || systemSuperState == SystemSuperState.PREPARING_SHOOT_WHILE_BACK_INTAKING
                || systemSuperState == SystemSuperState.PREPARING_SHOOT_WHILE_FRONT_INTAKING
                || systemSuperState == SystemSuperState.PREPARING_SHOOT_WHILE_DOUBLE_INTAKING;
    }

    private boolean IsRobotGoingToFeed()
    {
        return systemSuperState == SystemSuperState.FEEDING
                || systemSuperState == SystemSuperState.PREPARING_FEED
                || systemSuperState == SystemSuperState.FEEDING_WHILE_BACK_INTAKING
                || systemSuperState == SystemSuperState.FEEDING_WHILE_FRONT_INTAKING
                || systemSuperState == SystemSuperState.FEEDING_WHILE_DOUBLE_INTAKING
                || systemSuperState == SystemSuperState.PREPARING_FEED_WHILE_BACK_INTAKING
                || systemSuperState == SystemSuperState.PREPARING_FEED_WHILE_FRONT_INTAKING
                || systemSuperState == SystemSuperState.PREPARING_FEED_WHILE_DOUBLE_INTAKING;
    }
}
