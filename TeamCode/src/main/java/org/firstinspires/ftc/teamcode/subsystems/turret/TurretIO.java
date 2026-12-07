package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.utils.UtilsRBL;
import org.firstinspires.ftc.LyonLib.utils.VoltageCompensator;

public class TurretIO {
    private CRServo turretServo;
    private DcMotor turretEncoder;
    // private AnalogInput hallSensor;

    private double headingTicks = 0.0;
    private double headingRadiant = 0.0;
    private double headingDegrees = 0.0;

    private boolean hallSensorTrigered = false;
    
    private boolean isOutOfRange = false;

    private double voltage = 0.0;

    public double getHeadingRadiant(){return headingRadiant;};
    public double getHeadingDegrees(){return headingDegrees;};
    public double getHeadingTicks(){return headingTicks;};

    public double getTurretVoltage(){return turretServo.getPower();}

    public boolean isHallSensorTrigered(){return hallSensorTrigered;}
    public boolean isOutOfRange(){return isOutOfRange;}

    public TurretIO (HardwareMap hmap)
    {
        turretEncoder = hmap.get(DcMotor.class, TurretConstants.TURRET_ENCODEUR_NAME);

        turretServo = hmap.get(CRServo.class, TurretConstants.TURRET_NAME);
        // hallSensor = hmap.get(AnalogInput.class, TurretConstants.HALL_SENSOR_NAME);

        turretServo.setDirection(DcMotorSimple.Direction.REVERSE);
        //turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        //change
        //second change
        //please notice me
        //this time is the one
        //mabe this time ?
        //Finally ?
        //turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        reset();
    }

    public void update()
    {

        headingTicks = -turretEncoder.getCurrentPosition();
        headingRadiant = headingTicks / TurretConstants.TICKS_PER_RADAIANT;
        headingDegrees = headingTicks /TurretConstants.TICKS_PER_DEGREES;

        isOutOfRange =  TurretConstants.TURRET_MIN_ANGLE > headingRadiant|| headingRadiant > TurretConstants.TURRET_MAX_ANGLE;
        
        //hallSensorTrigered = UtilsRBL.isInRange(hallSensor.getVoltage(), TurretConstants.hallSensorMinWhenMagnet, TurretConstants.hallSensorTolerance);

        voltage = VoltageCompensator.getVoltage();
    }
    public void applyPower(double power)
    {
        if (!isOutOfRange() 
            || (TurretConstants.TURRET_MIN_ANGLE > headingRadiant && power > 0) 
            || (headingRadiant > TurretConstants.TURRET_MAX_ANGLE && power<0)
            )
        {
            turretServo.setPower(getVoltageCompensed(power));
        }
    }

    private void reset()
    {
        turretServo.setPower(0.0);
        turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private double getVoltageCompensed(double power)
    {
        double output = power * TurretConstants.TURRET_NOMINAL_VOLTAGE / VoltageCompensator.getVoltage();
        if (Math.abs(output) > 1.0)
        {
            output /= Math.abs(output);
        }
        return output;
    }


}
