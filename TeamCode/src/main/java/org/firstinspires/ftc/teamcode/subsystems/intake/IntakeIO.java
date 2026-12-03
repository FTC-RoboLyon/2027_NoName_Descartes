package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.LyonLib.utils.VoltageCompensator;

public class IntakeIO {
    private CRServo frontIntakeMotor;
    private CRServo backIntakeMotor;

    public IntakeIO(HardwareMap hmap)
    {
        frontIntakeMotor = hmap.get(CRServo.class, IntakeConstants.FRONT_MOTOR_NAME);
        backIntakeMotor = hmap.get(CRServo.class, IntakeConstants.BACK_MOTOR_NAME);

        frontIntakeMotor.setDirection(IntakeConstants.FRONT_MOTOR_REVERSED? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
        backIntakeMotor.setDirection(IntakeConstants.BACK_MOTOR_REVERSED? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
    }
    public void SetPower(double frontIntakePower, double backIntakePower)
    {
        frontIntakeMotor.setPower(getVoltageCompensed(frontIntakePower));
        backIntakeMotor.setPower(getVoltageCompensed(backIntakePower));
    }

    private double getVoltageCompensed(double power)
    {
        double output = power * IntakeConstants.VOLTAGE_COMPENSATION / VoltageCompensator.getVoltage();
        if (Math.abs(output) > 1.0)
        {
            output /= Math.abs(output);
        }
        return output;
    }
}
