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


    public TurretSubsystem(HardwareMap hmap, Telemetry telemetry,TurretIO turretIO,
                           ShooterParametersCalculator parametersCalculator){

        this.parametersCalculator = parametersCalculator;
        this.telemetry = telemetry;

        this.turretIO = turretIO;

        pidTurret = new PidRBL(TurretConstants.TURRET_KP, TurretConstants.TURRET_KI , TurretConstants.TURRET_KD);
        pidTurret.reset(turretIO.getHeadingTicks());
        pidTurret.setOutputLimits(-1, 1);
        pidTurret.setInputLimits(-Math.PI, Math.PI);
        pidTurret.setContinuous(true);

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

        if (turretIO.isOutOfRange())
        {
            isReseting = true;
            pidTurret.setContinuous(false);
        }

        if (!isReseting)
        {
            switch (controlMode)
            {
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

                            pidTurret.setSetpoint(parametersCalculator.getShootParam().targetTurretAngle);

                            turretIO.applyPower(pidTurret.calculateWithRealTime(turretIO.getHeadingTicks(), actualTime));
                            break;
                        default:
                            throw new IllegalStateException("turret system state isn't valid");
                    }
                    
                    break;
            }
        } 
        else
        {
            pidTurret.setSetpoint(0.0);
            turretIO.applyPower(pidTurret.calculateWithRealTime(turretIO.getHeadingTicks(), actualTime));
            if (UtilsRBL.isInRange(turretIO.getHeadingTicks(), pidTurret.getSetpoint(), TurretConstants.TURRET_TOLERANCE))
            {
                isReseting = false;
                pidTurret.setContinuous(true);
                pidTurret.reset(turretIO.getHeadingRadiant());
            }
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

    //public void resetTurret()
    //{
    //    turretIO.resetMotor();
   //     pidTurret.reset(turretIO.getHeadingTicks());
   // }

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
