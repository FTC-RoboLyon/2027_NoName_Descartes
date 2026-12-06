package org.firstinspires.ftc.teamcode.subsystems.feeder;

import org.firstinspires.ftc.teamcode.subsystems.feeder.FeederConstants;
import org.firstinspires.ftc.teamcode.subsystems.feeder.FeederIO;

import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.LyonLib.control.ControlMode;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import com.seattlesolvers.solverslib.command.SubsystemBase;

public class FeederSubsystem extends SubsystemBase{
    public enum WantedState
    {
        STAND_BY,
        FEED
    }

    public enum SystemState
    {
        IDLE,
        FEEDING,
        SLEEPING
    }

    private FeederIO feederIO;
    private DoubleSupplier manualPowerSupplier;
    private Telemetry telemetry;

    private WantedState wantedState = WantedState.STAND_BY;
    private SystemState systemState = SystemState.IDLE;
    private ControlMode controlMode = ControlMode.DISABLED;

    private double motorPower = 0.0;

    public FeederSubsystem(FeederIO io, Telemetry telemetry)
    {
        this.feederIO = io;
        this.telemetry = telemetry;
    }

    public void SetManualControlInputs(DoubleSupplier manualSupplier)
    {
        this.manualPowerSupplier = manualSupplier;
    }

    public void SetControlMode(ControlMode controlMode)
    {
        this.controlMode = controlMode;
    }

    public void ToggleControlMode()
    {
        if(controlMode == FeederConstants.EmergencyControlMode)
        {
            controlMode = FeederConstants.MainControlMode;
        }
        else
        {
            controlMode = FeederConstants.EmergencyControlMode;
        }
    }

    public void SetWantedState(WantedState wantedState)
    {
        this.wantedState = wantedState;
    }

    public SystemState getSystemState()
    {
        return systemState;
    }

    @Override 
    public void periodic()
    {
        if(controlMode.allowsStateMachine())
        {
            RunStateMachine();
        }

        switch(controlMode)
        {
            case DISABLED:
                motorPower = 0.0;
                break;

            case DUTY_CYCLE:
                switch(systemState)
                {
                    case IDLE:
                    case SLEEPING:
                        motorPower = 0.0;
                        break;

                    case FEEDING:
                        motorPower = FeederConstants.FEEDING_POWER;
                        break;

                    default:
                        throw new IllegalArgumentException("Unknown Feeder Wanted State used");  
                }
                break;

            case MANUAL_DUTY_CYCLE:
                motorPower = manualPowerSupplier.getAsDouble();
                break;

            default:
                throw new IllegalArgumentException("Unknown Feeder ControlMode used"); 
        }

        switch(controlMode)
        {
            case DISABLED:
            case DUTY_CYCLE:
            case MANUAL_DUTY_CYCLE:
                feederIO.setMotorPower(motorPower);
                break;

            default:
                throw new IllegalArgumentException("Unknown Feeder ControlMode used"); 
        }

        telemetry.addLine("--- Feeder ---");
        telemetry.addData("WantedState", wantedState);
        telemetry.addData("SystemState", systemState);
        telemetry.addData("ControlMode", controlMode);
        telemetry.addLine("");
    }

    private void RunStateMachine()
    {
        switch(wantedState)
        {
            case STAND_BY :
                systemState = SystemState.SLEEPING;
                break;

            case FEED:
                if(systemState != SystemState.FEEDING)
                {
                    systemState = SystemState.FEEDING;
                }
                break;

            default:
                throw new IllegalArgumentException("Unknown Feeder Wanted State used");
        }

        switch(systemState)
        {
            case IDLE:
                systemState = SystemState.SLEEPING;
                break;

            case SLEEPING:
            case FEEDING:
                break;

            default:
                throw new IllegalArgumentException("Unknown Feeder Wanted State used");
        }
    }
}
