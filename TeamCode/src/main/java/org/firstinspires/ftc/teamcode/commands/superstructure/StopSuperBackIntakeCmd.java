package org.firstinspires.ftc.teamcode.commands.superstructure;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.superstructure.Superstructure;

public class StopSuperBackIntakeCmd extends CommandBase{

    private Superstructure superstructure;

    public StopSuperBackIntakeCmd(Superstructure superstructure)
    {
        this.superstructure = superstructure;
    }

    @Override
    public void initialize()
    {
        switch(superstructure.GetWantedSuperState())
        {
            case BACK_INTAKE:
                superstructure.SetWantedSuperState(Superstructure.WantedSuperState.STAND_BY);
                break;

            case DOUBLE_INTAKE:
                superstructure.SetWantedSuperState(Superstructure.WantedSuperState.FRONT_INTAKE);
                break;

            case SHOOT_BACK_INTAKING:
                superstructure.SetWantedSuperState(Superstructure.WantedSuperState.SHOOT);
                break;

            case SHOOT_DOUBLE_INTAKING:
                superstructure.SetWantedSuperState(Superstructure.WantedSuperState.SHOOT_FRONT_INTAKING);
                break;

            case FEED_BACK_INTAKING:
                superstructure.SetWantedSuperState(Superstructure.WantedSuperState.FEED_ALLIANCE_ZONE);
                break;

            case FEED_DOUBLE_INTAKING:
                superstructure.SetWantedSuperState(Superstructure.WantedSuperState.FEED_FRONT_INTAKING);
                break;

            case PREPARE_SHOOT_BACK_INTAKING:
                superstructure.SetWantedSuperState(Superstructure.WantedSuperState.PREPARE_SHOOT);
                break;

            case PREPARE_SHOOT_DOUBLE_INTAKING:
                superstructure.SetWantedSuperState(Superstructure.WantedSuperState.PREPARE_SHOOT_FRONT_INTAKING);
                break;

            default:
                break;      
        }
    }

    @Override 
    public boolean isFinished()
    {
        return true;
    }
}