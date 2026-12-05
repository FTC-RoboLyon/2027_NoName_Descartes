package org.firstinspires.ftc.teamcode.commands.superstructure;

import org.firstinspires.ftc.teamcode.subsystems.superstructure.Superstructure;

import com.seattlesolvers.solverslib.command.CommandBase;

public class SetTargetSideCmd extends CommandBase{
    private Superstructure superstructure;
    private Superstructure.TargetSide targetSide;

    public SetTargetSideCmd(Superstructure superstructure, Superstructure.TargetSide targetSide)
    {
        this.superstructure = superstructure;
        this.targetSide = targetSide;  
    }

    @Override 
    public void initialize()
    {
        superstructure.SetTargetSide(targetSide);
    }

    @Override 
    public boolean isFinished()
    {
        return true;
    }
}
