package org.firstinspires.ftc.teamcode.subsystems.feeder;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.utils.VoltageCompensator;
import org.firstinspires.ftc.teamcode.subsystems.feeder.FeederConstants;


public class FeederIO {
    private CRServo feederMotor;

    public FeederIO(HardwareMap hmap)
    {
        feederMotor = hmap.get(CRServo.class, FeederConstants.MOTOR_NAME);

        feederMotor.setDirection(FeederConstants.MOTOR_REVERSED ? CRServo.Direction.FORWARD : CRServo.Direction.REVERSE);
    }

    public void setMotorPower(double power)
    {
        feederMotor.setPower(getVoltageCompensed(power));
    }

    private double getVoltageCompensed(double power)
    {
        power = power * FeederConstants.NOMINAL_VOLTAGE / VoltageCompensator.getVoltage();
        if(Math.abs(power) > 1.0)
        {
            power /= Math.abs(power);
        }
        return power;
    }
}
