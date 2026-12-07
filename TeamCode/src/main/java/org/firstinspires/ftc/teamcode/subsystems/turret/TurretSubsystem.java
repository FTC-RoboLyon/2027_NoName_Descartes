package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import android.R.bool;

import java.util.function.DoubleSupplier;
import java.util.function.BooleanSupplier;

import org.firstinspires.ftc.LyonLib.control.ControlMode;
import org.firstinspires.ftc.LyonLib.control.PidRBL;
import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.utils.UtilsRBL;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.shooterParametersCalculator.ShooterParametersCalculator;

@Config
public class TurretSubsystem extends SubsystemBase {

    private Telemetry telemetry;

    private DoubleSupplier turretManualVoltageSupplier = ()-> 0.0;
    private BooleanSupplier faceNearTrigger, faceWithCellTrigger, faceTargetFromFlowerTrigger, faceDefaultPos = ()-> false;

    private double targetAngle = 0.0;
    private PidRBL pidTurret;
    private TurretIO turretIO;
    private ShooterParametersCalculator parametersCalculator;

    private double actualTime = 0.0;
    private boolean isReseting = false;
    //boolean isInit = true;
    //ceci est un changement



    public enum WantedState{
        STAND_BY,
        STOP,
        TRACK_TARGET_POS,
    }

    public enum SystemState{
        IDLE,
        STOPPED,

        SEARCHING_TARGET_POS,
        LOOKING_AT_TARGET
    }
    private WantedState wantedState = WantedState.STAND_BY;
    private SystemState systemState = SystemState.IDLE;

    private ControlMode controlMode = ControlMode.DISABLED;

    public ControlMode getControlMode() {return controlMode;}
    public void setControlMode(ControlMode controlMode) {this.controlMode = controlMode;}

    public void setWantedState(WantedState state){wantedState = state;}
    public SystemState getSystemState(){return systemState;}

    public void ToggleControlMode()
    {
        if(controlMode == TurretConstants.EmergencyConntrolMode)
        {
            controlMode = TurretConstants.MainConntrolMode;
        }
        else
        {
            controlMode = TurretConstants.EmergencyConntrolMode;
        }
    }

    public TurretSubsystem(TurretIO turretIO, Telemetry telemetry,
                           ShooterParametersCalculator parametersCalculator){

        this.parametersCalculator = parametersCalculator;
        this.telemetry = telemetry;

        this.turretIO = turretIO;

        pidTurret = new PidRBL(TurretConstants.TURRET_KP, TurretConstants.TURRET_KI , TurretConstants.TURRET_KD);
        pidTurret.reset(turretIO.getHeadingTicks());
        pidTurret.setOutputLimits(-1, 1);
        pidTurret.setInputLimits(-Math.PI * 2, Math.PI * 2);
        pidTurret.setContinuous(false);

        systemState = SystemState.IDLE;
        wantedState = WantedState.STAND_BY;

    }

    public void setTurretManualVoltageSupplier(DoubleSupplier supplier){turretManualVoltageSupplier = supplier;}

     public void setTurretSuppliers(BooleanSupplier faceNearTrigger, BooleanSupplier faceWithCellTrigger, BooleanSupplier faceTargetFromFlowerTrigger , BooleanSupplier faceDefaultPos)
    {
        this.faceNearTrigger = faceNearTrigger;
        this.faceWithCellTrigger = faceWithCellTrigger;
        this.faceTargetFromFlowerTrigger = faceTargetFromFlowerTrigger;
        this.faceDefaultPos = faceDefaultPos;
    }

    @Override
    public void periodic(){
        turretIO.update();
        pidTurret.setGains(TurretConstants.TURRET_KP, TurretConstants.TURRET_KI , TurretConstants.TURRET_KD); //TODO : suppress after tuning coefs (or before adding a updatePIDcoef() fonction)


        actualTime = System.nanoTime();

        if (controlMode.allowsStateMachine())
            RunStateMachine();

        switch (controlMode)
        {
            case DISABLED:
                turretIO.applyPower(0.0);

            case MANUAL_DUTY_CYCLE:

                turretIO.applyPower(turretManualVoltageSupplier.getAsDouble());
                break;

            case MANUAL_POSITION:

                break;    

             case POSITION_DUTYCYCLE_PID :
                
                switch (systemState)
               {
                    case IDLE:
                    case STOPPED:
                        turretIO.applyPower(0.0);    
                        break;

                    case SEARCHING_TARGET_POS:
                    case LOOKING_AT_TARGET:

                        pidTurret.setSetpoint(calculateBestTarget(parametersCalculator.getShootParam().targetTurretAngle));

                        turretIO.applyPower(pidTurret.calculateWithRealTime(turretIO.getHeadingTicks(), actualTime));
                        break;
                    default:
                         throw new IllegalStateException("turret system state isn't valid");
                }
                    
                break;
        }
        
        

        telemetry.addData("TargetPosRadiant", pidTurret.getSetpoint() / TurretConstants.TICKS_PER_RADAIANT);
        telemetry.addLine();
        telemetry.addData("CurrentHeadingRadiant", turretIO.getHeadingRadiant());
        telemetry.addData("CurrentHeadingDegrees", turretIO.getHeadingTicks() / TurretConstants.TICKS_PER_DEGREES);
        telemetry.addLine();
        telemetry.addData("TurretMotorPower", turretIO.getTurretVoltage());
        telemetry.addLine();
        //ttTelemetry().addData("degrees angle from origin to red public cell",Math.toDegrees(calculateTargetRadiantWithPosition(TurretConstants.redPublicCellPos) ));
        telemetry.addData("Turret wanted state", wantedState);
        telemetry.addData("Turret system state", systemState);
    }

    private void RunStateMachine(){
        switch (wantedState){
            case STAND_BY:
                if (systemState != SystemState.IDLE)
                    pidTurret.reset(turretIO.getHeadingTicks());

                systemState = SystemState.IDLE;
                break;

            case STOP:

                if (systemState != SystemState.STOPPED)
                    pidTurret.reset(turretIO.getHeadingTicks());

                systemState = SystemState.STOPPED;

                break;
            case TRACK_TARGET_POS:

                if (systemState != SystemState.LOOKING_AT_TARGET)
                    systemState = SystemState.SEARCHING_TARGET_POS;

                break;
            default:
                telemetry.addLine("Please enter a valid turret Wanted state");
        }

        boolean alignedWithTarget = UtilsRBL.isInRange(turretIO.getHeadingTicks(), pidTurret.getSetpoint(), TurretConstants.TURRET_TOLERANCE);

        switch (systemState)
        {
            case IDLE:
            case STOPPED:    
                break;

            case SEARCHING_TARGET_POS:

                if (alignedWithTarget)
                    systemState = SystemState.LOOKING_AT_TARGET;
                break;

            case LOOKING_AT_TARGET:
                break;

            default:
                throw new IllegalStateException("turret system state isn't valid");
        }
    }



    // private double calculateBestTarget(double target)
    // {
    //     double distance = target - turretIO.getHeadingRadiant();
    //     if (Math.abs(distance) > Math.PI)
    //     {
    //         double wrappedTurrePos = turretIO.getHeadingRadiant() % (2*Math.PI);
    //         target = target < wrappedTurrePos? target - 2*Math.PI : target + 2*Math.PI;
    //     }
    //     if (target > TurretConstants.TURRET_MAX_ANGLE)
    //     {
    //         target -= 2*Math.PI;
    //     }
    //     if (target < TurretConstants.TURRET_MIN_ANGLE)
    //     {
    //         target += 2*Math.PI;
    //     }

    //     return UtilsRBL.clamp(TurretConstants.TURRET_MIN_ANGLE, target ,TurretConstants.TURRET_MAX_ANGLE);  //just a security for the robot's neck
    // }

    private double calculateBestTarget(double target)
    {
        double pos = turretIO.getHeadingRadiant();

        double bestTarget = target;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int i = -1; i <= 1; i++)
        {
            double possibleBestTarget = target + i * 2.0 * Math.PI;

            if (possibleBestTarget < TurretConstants.TURRET_MIN_ANGLE ||
                possibleBestTarget > TurretConstants.TURRET_MAX_ANGLE)
            {
                continue;
            }

            double distance = Math.abs(possibleBestTarget - pos);

            if (distance < bestDistance)
            {
              bestDistance = distance;
              bestTarget = possibleBestTarget;
            }
        }

        return UtilsRBL.clamp(TurretConstants.TURRET_MIN_ANGLE, bestTarget, TurretConstants.TURRET_MAX_ANGLE);
    }
    //public void init(){
    //    if (!turretIO.isHallSensorTrigered()){
    //        turretIO.applyPower(0.5);
    //    }
    //    else
    //    {
    //        if (turretIO.getHeadingRadiant() >180){
    //        turretIO.resetMotor();
    //        isInit = true;
    //        }
    //    }
    //}


}
