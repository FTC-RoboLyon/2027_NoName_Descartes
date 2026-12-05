package org.firstinspires.ftc.teamcode.tests;

import org.firstinspires.ftc.teamcode.subsystems.turret.TurretIO;
import org.firstinspires.ftc.LyonLib.control.PidRBL;
import org.firstinspires.ftc.LyonLib.utils.VoltageCompensator;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp 
@Config 
public class PidTurret extends OpMode{

    TurretIO turret;

    private PidRBL pidTurret;
    public static double targetRadians = 0.0;

    public static double TURRET_KP = 0.0;
    public static double TURRET_KI = 0.0;
    public static double TURRET_KD = 0.0;
    MultipleTelemetry telem;

    VoltageCompensator voltageCompensator;
    @Override 
    public void init(){
        telem = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        turret = new TurretIO(hardwareMap);
        turret.reset();

        pidTurret = new PidRBL(TURRET_KP, TURRET_KI , TURRET_KD);
        pidTurret.reset(turret.getHeadingTicks());
        pidTurret.setOutputLimits(-1, 1);
        pidTurret.setInputLimits(-Math.PI, Math.PI);
        pidTurret.setContinuous(true);

        voltageCompensator = new VoltageCompensator(hardwareMap);


    }

    
    @Override 
    public void loop(){
        turret.update();

        pidTurret.setGains(TURRET_KP, TURRET_KI , TURRET_KD);

        if (gamepad1.aWasPressed())
        {
            targetRadians = TurretConstants.ANGLE_NEAR;
        }
        if (gamepad1.bWasPressed())
        {
            targetRadians = TurretConstants.ANGLE_FACED_WITH_CELL;
        }
        if (gamepad1.yWasPressed())
        {
            targetRadians = TurretConstants.ANGLE_FROM_FLOWER;
        }

        double pidOutput = pidTurret.calculateWithRealTime(targetRadians, turret.getHeadingRadiant(), System.nanoTime()/ 10e6 );
        turret.applyPower(pidOutput);

        telem.addData("targetRadians", targetRadians);
        telem.addData("pid output", pidOutput);
        telem.addData("ActualRadians", turret.getHeadingRadiant());
        telem.addData("ActualDegrees", turret.getHeadingDegrees());
        telem.update();
    }
}