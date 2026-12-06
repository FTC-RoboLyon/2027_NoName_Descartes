package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.LyonLib.control.ControlMode;
import org.firstinspires.ftc.LyonLib.control.FeedForwardModel;
import org.firstinspires.ftc.LyonLib.control.PidRBL;
import org.firstinspires.ftc.LyonLib.utils.UtilsRBL;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.shooterParametersCalculator.ShooterParametersCalculator;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel.FlywheelIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Hood.HoodIO;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Hood.HoodConstants;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class ShooterSubsystem extends SubsystemBase {

    private HoodIO hoodIO;
    private FlywheelIO flywheelIO;
    private ShooterParametersCalculator shooterParametersCalculator;

    private Telemetry telemetry;

    private PidRBL flywheelPID = new PidRBL(FlywheelConstants.FLYWHEEL_MOTOR_KP, FlywheelConstants.FLYWHEEL_MOTOR_KI, FlywheelConstants.FLYWHEEL_MOTOR_KD);
    private FeedForwardModel flywheelFeedForward = new FeedForwardModel(FlywheelConstants.FLYWHEEL_MOTOR_KS, FlywheelConstants.FLYWHEEL_MOTOR_KV, 0.0);

    private PidRBL hoodPID = new PidRBL(HoodConstants.HOOD_KP, HoodConstants.HOOD_KI, HoodConstants.HOOD_KD);

    private BooleanSupplier shootNearTrigger, shootFacedWithCellTrigger, shootFromFlowerTrigger, stopSupplier;
    private DoubleSupplier flywheelManualVoltage = ()-> 0.0;

    private double flywheelTargetSpeed = 0.0;
    private double hoodTargetAngle = 0.0;
    private boolean isAtTargetSpeed = false;
    private boolean isAtTargetAngle = false;

    public enum WantedState
    {
        STAND_BY,
        STOP,

        SHOOT_TO_TARGET
    }

    public enum SystemState
    {
        IDLE,
        STOPPED,

        PREPARING_SHOOT_TARGET,
        READY_TO_SHOOT_TARGET
    }

    private WantedState wantedState = WantedState.STAND_BY;
    private SystemState systemState = ShooterSubsystem.SystemState.IDLE;

    public SystemState getSystemState() {return systemState;}
    public WantedState getWantedState() {return wantedState;}
    public void setWantedState(WantedState wantedState){this.wantedState = wantedState;}


    private ControlMode flywheelControlMode = ControlMode.MANUAL_VELOCITY;
    private ControlMode hoodControlMode = ControlMode.MANUAL_POSITION;

    public ControlMode getFlywheelControlMode() {return flywheelControlMode;}
    public void setFlywheelControlMode(ControlMode flywheelControlMode) {this.flywheelControlMode = flywheelControlMode;}

    public ControlMode getHoodControlMode() {return hoodControlMode;}
    public void setHoodControlMode(ControlMode hoodControlMode) {this.hoodControlMode = hoodControlMode;}

    public void ToggleHoodControlMode()
    {
        if(hoodControlMode == HoodConstants.EmergencyConntrolMode)
        {
            hoodControlMode = HoodConstants.MainConntrolMode;
        }
        else
        {
            hoodControlMode = HoodConstants.EmergencyConntrolMode;
        }
    }

    public void ToggleFlywheelControlMode()
    {
        if(flywheelControlMode == FlywheelConstants.EmergencyConntrolMode)
        {
            flywheelControlMode = FlywheelConstants.MainConntrolMode;
        }
        else
        {
            flywheelControlMode = FlywheelConstants.EmergencyConntrolMode;
        }
    }

    public ShooterSubsystem(HoodIO hoodIO, FlywheelIO flywheelIO, ShooterParametersCalculator shooterParametersCalculator)
    {
        this.hoodIO = hoodIO;
        this.flywheelIO = flywheelIO;
        this.shooterParametersCalculator = shooterParametersCalculator;

        flywheelPID.setOutputLimits(-1.0, 1.0);
        flywheelFeedForward.setOutputLimits(-1.0, 1.0);

        hoodPID.setOutputLimits(-1.0, 1.0);

    }

    public ShooterSubsystem(HoodIO hoodIO, FlywheelIO flywheelIO, ShooterParametersCalculator shooterParametersCalculator, Telemetry telemetry)
    {
        this(hoodIO, flywheelIO, shooterParametersCalculator);
        this.telemetry = telemetry;
    }

    public void setSuppliersManualSpeed(BooleanSupplier shootNearTrigger, BooleanSupplier shootFacedWithCellTrigger, BooleanSupplier shootFromFlowerTrigger , BooleanSupplier stopSupplier)
    {
        this.shootNearTrigger = shootNearTrigger;
        this.shootFacedWithCellTrigger = shootFacedWithCellTrigger;
        this.shootFromFlowerTrigger = shootFromFlowerTrigger;
        this.stopSupplier = stopSupplier;
    }

    public void setFlywheelManualVoltageSupplier(DoubleSupplier flywheelManualVoltage)
    {
        this.flywheelManualVoltage = flywheelManualVoltage;
    }

    public void reset()
    {
        flywheelIO.reset();
    }

    @Override
    public void periodic()
    {
        flywheelIO.update();
        hoodIO.update();

        if (hoodControlMode.allowsStateMachine() || flywheelControlMode.allowsStateMachine())
            {
                RunStateMachine();
            }
            
        switch (hoodControlMode)
        {
            case MANUAL_POSITION:

                // if (shootNearTrigger.getAsBoolean())
                //     {
                //         hoodTargetAngle = HoodConstants.HOOD_ANGLE_NEAR;
                //     }
                    
                // if (shootFacedWithCellTrigger.getAsBoolean())
                //     {
                //         hoodTargetAngle = HoodConstants.HOOD_ANGLE_FACED_WITH_CELL;
                //     }
                    
                // if (shootFromFlowerTrigger.getAsBoolean())
                //     {
                //         hoodTargetAngle = HoodConstants.HOOD_ANGLE_FROM_FLOWER;
                //     }
                    

                hoodIO.setPos(hoodTargetAngle);
                break;

            case MANUAL_DUTY_CYCLE:
                break;
            case POSITION_VOLTAGE_PID:
                switch (systemState)
                {
                    case IDLE:
                        break;

                    case STOPPED:
                        hoodIO.setPos(HoodConstants.HOOD_DEFAULT_POS);
                        break;
                    case PREPARING_SHOOT_TARGET:
                    case READY_TO_SHOOT_TARGET:

                        hoodIO.setPosRad(hoodTargetAngle);//+ (flywheelTargetSpeed - flywheelIO.getFlywheelVelocity()) * HoodConstants.HOOD_VELOCITY_COMPENSATION);   //for later
                        break;

                    default:
                        throw new IllegalStateException("System state isn't valid");
                }
                break;
            case DISABLED:
                break;
            default:
                throw new IllegalStateException("Unsupported Control Mode used for hood");
        }

        switch (flywheelControlMode)
        {
            case MANUAL_VELOCITY:
                // if (shootNearTrigger.getAsBoolean())
                //     {
                //         flywheelTargetSpeed = FlywheelConstants.FLYWHEEL_SPEED_NEAR;
                //     }
                    

                // if (shootFacedWithCellTrigger.getAsBoolean())
                //     {
                //         flywheelTargetSpeed = FlywheelConstants.FLYWHEEL_SPEED_FACED_WITH_CELL;
                //     }
                    

                // if (shootFromFlowerTrigger.getAsBoolean())
                //     {
                //         flywheelTargetSpeed = FlywheelConstants.FLYWHEEL_SPEED_FROM_FLOWER;
                //     }

                // if (stopSupplier.getAsBoolean())
                //     {
                //         flywheelTargetSpeed = 0.0;
                //     }

                flywheelIO.applyPower(
                        flywheelFeedForward.calculate(flywheelTargetSpeed)
                                + flywheelPID.calculate(flywheelTargetSpeed, flywheelIO.getFlywheelVelocity())
                );
                break;
            case MANUAL_DUTY_CYCLE:
                flywheelIO.applyPower(flywheelManualVoltage.getAsDouble());
                break;
            case VELOCITY_DUTYCYCLE_PID_FF:
                switch (systemState)
                {
                    case IDLE:
                        flywheelIO.applyPower(0.0);
                        break;

                    case STOPPED:
                        // flywheelIO.applyPower(0.0);
                        break;

                    case PREPARING_SHOOT_TARGET:
                    case READY_TO_SHOOT_TARGET:
                        flywheelIO.applyPower(
                                flywheelFeedForward.calculate(flywheelTargetSpeed)
                                        + flywheelPID.calculate(flywheelTargetSpeed, flywheelIO.getFlywheelVelocity())
                        );
                        break;

                    default:
                        throw new IllegalStateException("System state isn't valid");
                }
                break;
            case DISABLED:
                break;
            default:
                throw new IllegalStateException("Unsupported Control Mode used for Flywheel");
        }

        telemetry.addLine("--- Shooter ---");
        telemetry.addData("WantedState", wantedState);
        telemetry.addData("SystemState", systemState);
        telemetry.addData("FlywheelControlMode", flywheelControlMode);
        telemetry.addData("HoodControlMode", hoodControlMode);
        telemetry.addLine("");
        telemetry.addData("target speed", flywheelTargetSpeed);
        telemetry.addData("real speed", flywheelIO.getFlywheelVelocity());
        // telemetry.addData("NearSupplier", shootNearTrigger.getAsBoolean());
        // telemetry.addData("FlowerSupplier", shootFromFlowerTrigger.getAsBoolean());
        // telemetry.addData("FacedSupplier", shootFacedWithCellTrigger.getAsBoolean());
        telemetry.addLine("");
    }

    private void RunStateMachine()
    {
        switch (wantedState)
        {
            case STAND_BY:

                // if (systemState != SystemState.IDLE)
                //     {
                //         systemState = SystemState.IDLE;
                //     }
                    
                // break;

            case STOP:

                if (systemState != SystemState.STOPPED)
                    {
                        systemState = SystemState.STOPPED;
                    }
                    

                flywheelTargetSpeed = 0.0;
                hoodTargetAngle = HoodConstants.HOOD_DEFAULT_POS;
                break;

            case SHOOT_TO_TARGET:

                if (systemState != SystemState.READY_TO_SHOOT_TARGET)
                    {
                        systemState = SystemState.PREPARING_SHOOT_TARGET;
                    }
                    

                flywheelTargetSpeed = shooterParametersCalculator.getShootParam().flywheelSpeed;
                hoodTargetAngle = shooterParametersCalculator.getShootParam().hoodAngle;
                break;

            default:
                throw new IllegalStateException("Please enter a valid shooter wanted state");
        }

        isAtTargetSpeed = UtilsRBL.isInRange(flywheelIO.getFlywheelVelocity(), flywheelTargetSpeed, FlywheelConstants.FLYWHEEL_TOLERANCE);
        isAtTargetAngle = UtilsRBL.isInRange(hoodIO.getHoodAngle(), hoodTargetAngle, HoodConstants.HOOD_TOLERANCE);

        switch (systemState)
        {
            case IDLE:
            case STOPPED:
                break;

            case PREPARING_SHOOT_TARGET:
                if (isAtTargetSpeed)
                    {
                        systemState = SystemState.READY_TO_SHOOT_TARGET;
                    }
                    
                break;

            case READY_TO_SHOOT_TARGET:
                break;
            default:
                throw new IllegalStateException("System state isn't valid");
        }
    }

}
