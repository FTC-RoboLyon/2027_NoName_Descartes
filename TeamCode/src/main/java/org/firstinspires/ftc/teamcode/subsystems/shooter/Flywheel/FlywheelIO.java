package org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;


import org.firstinspires.ftc.LyonLib.utils.UtilsRBL;
import org.firstinspires.ftc.LyonLib.utils.VoltageCompensator;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlywheelIO {

    private Telemetry telemetry;
    private CRServo flywheelMotor;
    private DcMotorEx flywheelEncodeur;
    private double flywheelMotorPower = 0.0;
    private double flywheelVelocity = 0.0; //In RPM

    private double lastPos = 0.0;
    private double lastTime = 0.0;
    private double lastSpeed = 0.0;
    private boolean firstIteration = true;

    private double voltage = 0.0;

    public double getFlywheelMotorPower() {return flywheelMotorPower;}
    public double getFlywheelVelocity() {return flywheelVelocity;}

    public FlywheelIO (HardwareMap hmap)
    {
        flywheelMotor = hmap.get(CRServo.class, FlywheelConstants.FLYWHEEL_MOTOR_NAME);
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelMotor.setPower(0.0);

        flywheelEncodeur = hmap.get(DcMotorEx.class, FlywheelConstants.FLYWHEEL_ENCODEUR_NAME);
       
        reset();
    }

    public FlywheelIO(HardwareMap hmap, Telemetry telemetry)
    {
        this(hmap);

        this.telemetry = telemetry;
    }

    public void update(){
        calculateFlywheelVelocity();
        telemetry.addData("consigne", flywheelMotor.getPower());
        voltage = VoltageCompensator.getVoltage();
        telemetry.addData("voltage", voltage);
    }

    public void applyPower(double power)
    {
        flywheelMotor.setPower(getVoltageCompensed(power));
    }

    public void reset(){
        flywheelEncodeur.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelEncodeur.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        firstIteration = true;
    }

    private void calculateFlywheelVelocity(){
        double currentPos = -flywheelEncodeur.getCurrentPosition();
        double dPos = currentPos - lastPos; // in ticks

        double actualTime = System.nanoTime() / 1.0e9; // in seconds
        double dTime = actualTime - lastTime;

        if(firstIteration)
        {
            lastPos = currentPos;
            lastTime = actualTime;
            firstIteration = false;
        }

        double tickPerSeconds = dPos / dTime; // in ticks per second
        flywheelVelocity = tickPerSeconds / FlywheelConstants.FLYWHEEL_TICKS_PER_ROTATION * 60; //In RPM
        flywheelVelocity = FlywheelConstants.FLYWHEEL_VELOCITY_FILTER_ALPHA * flywheelVelocity + (1 - FlywheelConstants.FLYWHEEL_VELOCITY_FILTER_ALPHA) * lastSpeed;

        lastPos = currentPos;
        lastTime = actualTime;
        lastSpeed = flywheelVelocity;

    }

    private double getVoltageCompensed(double power)
    {
        double output = power * FlywheelConstants.FLYWHEEL_NOMINAL_VOLTAGE / VoltageCompensator.getVoltage();
        if (Math.abs(output) > 1.0)
        {
            output /= Math.abs(output);
        }
        return output;
    }
}
