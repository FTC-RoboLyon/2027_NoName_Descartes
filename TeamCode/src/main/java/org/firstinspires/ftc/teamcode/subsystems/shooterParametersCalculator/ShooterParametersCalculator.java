package org.firstinspires.ftc.teamcode.subsystems.shooterParametersCalculator;

import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.LyonLib.kinematics.Pose3d;
import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Hood.HoodConstants;

import java.util.function.Supplier;

public class ShooterParametersCalculator {
    private Telemetry telemetry;

    double xRobot;
    double yRobot;
    double headingRobot;
    private double distanceToTarget = 0.0;

    private Supplier<Pose2d> getRobotPos;
    //private Pose2d RobotSpeed;

    private double lastRobotX = 0.0;
    private double lastRobotY = 0.0;
    private double lastRobotHeading = 0.0;
    private double lastTime = 0.0;

    private boolean sotm = false;

    private Pose2d robotSpeed = new Pose2d();
    public Pose2d getRobotSpeed(){return robotSpeed;}


    public void setTargetPos(Pose3d pos){shootParam.targetPosField = pos;}
    public Pose3d getTargetPos(){return shootParam.targetPosField;}

    private InterpLUT flywheelInterpolator = new InterpLUT();
    private InterpLUT hoodInterpolator = new InterpLUT();
    private InterpLUT timeOfFlightInterpolator = new InterpLUT();

    public class ShootParameters
    {
        public Pose3d targetPosField = new Pose3d();
        public double hiveAngle = 0.0;

        public Pose3d targetPosRobot = new Pose3d();

        public double flywheelSpeed = 0.0;
        public double hoodAngle = HoodConstants.HOOD_DEFAULT_POS;
        public double targetTurretAngle = 0.0;

        public boolean isShootPossible = false;
    }

    private ShootParameters shootParam;
    public ShootParameters getShootParam()
    {
        if (shootParam == null)
            shootParam = new ShootParameters();
        return shootParam;
    }

    public ShooterParametersCalculator(Supplier<Pose2d> position, Telemetry telemetry)
    {
        getRobotPos = position;
        this.telemetry = telemetry;

        flywheelInterpolator.add(ShooterParametersConstants.input1, ShooterParametersConstants.flywheelSpeed1);
        flywheelInterpolator.add(ShooterParametersConstants.input2, ShooterParametersConstants.flywheelSpeed2);
        flywheelInterpolator.add(ShooterParametersConstants.input3, ShooterParametersConstants.flywheelSpeed3);
        flywheelInterpolator.add(ShooterParametersConstants.input4, ShooterParametersConstants.flywheelSpeed4);
        flywheelInterpolator.add(ShooterParametersConstants.input5, ShooterParametersConstants.flywheelSpeed5);
        flywheelInterpolator.add(ShooterParametersConstants.input6, ShooterParametersConstants.flywheelSpeed6);
        flywheelInterpolator.add(ShooterParametersConstants.input7, ShooterParametersConstants.flywheelSpeed7);

        hoodInterpolator.add(ShooterParametersConstants.input1, ShooterParametersConstants.hoodAngle1);
        hoodInterpolator.add(ShooterParametersConstants.input2, ShooterParametersConstants.hoodAngle2);
        hoodInterpolator.add(ShooterParametersConstants.input3, ShooterParametersConstants.hoodAngle3);
        hoodInterpolator.add(ShooterParametersConstants.input4, ShooterParametersConstants.hoodAngle4);
        hoodInterpolator.add(ShooterParametersConstants.input5, ShooterParametersConstants.hoodAngle5);
        hoodInterpolator.add(ShooterParametersConstants.input6, ShooterParametersConstants.hoodAngle6);
        hoodInterpolator.add(ShooterParametersConstants.input7, ShooterParametersConstants.hoodAngle7);
        

        timeOfFlightInterpolator.add(ShooterParametersConstants.input1, ShooterParametersConstants.timeOfFlight1);
        timeOfFlightInterpolator.add(ShooterParametersConstants.input2, ShooterParametersConstants.timeOfFlight2);
        timeOfFlightInterpolator.add(ShooterParametersConstants.input3, ShooterParametersConstants.timeOfFlight3);
        timeOfFlightInterpolator.add(ShooterParametersConstants.input4, ShooterParametersConstants.timeOfFlight4);
        timeOfFlightInterpolator.add(ShooterParametersConstants.input5, ShooterParametersConstants.timeOfFlight5);
        timeOfFlightInterpolator.add(ShooterParametersConstants.input6, ShooterParametersConstants.timeOfFlight6);
        timeOfFlightInterpolator.add(ShooterParametersConstants.input7, ShooterParametersConstants.timeOfFlight7);

        flywheelInterpolator.createLUT();
        hoodInterpolator.createLUT();
        timeOfFlightInterpolator.createLUT();
    }

    public void update()
    {
        xRobot = getRobotPos.get().xMeters;
        yRobot = getRobotPos.get().yMeters;
        headingRobot = getRobotPos.get().headingRadians;

        calculateRobotspeed();

        distanceToTarget = Math.sqrt(
                Math.pow(shootParam.targetPosField.xMeters - getRobotPos.get().xMeters, 2)
                        + Math.pow(shootParam.targetPosField.yMeters - getRobotPos.get().yMeters, 2)
        );

        shootParam.flywheelSpeed = flywheelInterpolator.get(distanceToTarget);
        shootParam.hoodAngle = hoodInterpolator.get(distanceToTarget);


        shootParam.targetPosRobot.xMeters = Math.cos(headingRobot - TurretConstants.OFFSET_HEADING) * (shootParam.targetPosField.xMeters - xRobot)
                + Math.sin(headingRobot - TurretConstants.OFFSET_HEADING) * (shootParam.targetPosField.yMeters - yRobot);

        shootParam.targetPosRobot.yMeters = -Math.sin(headingRobot - TurretConstants.OFFSET_HEADING) * (shootParam.targetPosField.xMeters - xRobot)
                + Math.cos(headingRobot - TurretConstants.OFFSET_HEADING) * (shootParam.targetPosField.yMeters - yRobot);

        shootParam.targetTurretAngle = Math.atan2(shootParam.targetPosRobot.yMeters, shootParam.targetPosRobot.xMeters);
        if (shootParam.targetTurretAngle<0.0)
        {
            shootParam.targetTurretAngle += 2* Math.PI;
        }

        telemetry.addData("distance to target", distanceToTarget);

    }

    private void calculateRobotspeed()
    {
        double deltaRobotX = xRobot - lastRobotX;
        double deltaRobotY = yRobot - lastRobotY;
        double deltaRobotHeading = headingRobot - lastRobotHeading;

        double actualTime = System.nanoTime()/10e9;
        double deltaTime = actualTime - lastTime;

        robotSpeed = new Pose2d(deltaRobotX/deltaTime, deltaRobotY/deltaTime, deltaRobotHeading/deltaTime);

        lastRobotX = xRobot;
        lastRobotY = yRobot;
        lastRobotHeading = headingRobot;
    }


    //private double getTurretTargetAngle() {
    //    double xRobot = getRobotPos.get().xMeters;
    //    double yRobot = getRobotPos.get().yMeters;
    //    double headingRobot = getRobotPos.get().headingRadians;
//
    //    double xTargetRobot = Math.cos(headingRobot - TurretConstants.offsetHeading) * (targetPos.xMeters - xRobot)
    //            + Math.sin(headingRobot - TurretConstants.offsetHeading) * (targetPos.yMeters - yRobot);
//
    //    double yTargetRobot = -Math.sin(headingRobot - TurretConstants.offsetHeading) * (targetPos.xMeters - xRobot)
    //            + Math.cos(headingRobot - TurretConstants.offsetHeading) * (targetPos.yMeters - yRobot);
//
    //    return Math.atan2(yTargetRobot, xTargetRobot);
    //}
}