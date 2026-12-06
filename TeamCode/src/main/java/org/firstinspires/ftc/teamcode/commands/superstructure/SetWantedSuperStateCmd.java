package org.firstinspires.ftc.teamcode.commands.superstructure;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.superstructure.Superstructure.SystemSuperState;
import org.firstinspires.ftc.teamcode.subsystems.superstructure.Superstructure.WantedSuperState;

public class SetWantedSuperStateCmd extends CommandBase{

    private Superstructure superstructure;
    private final Superstructure.WantedSuperState wantedSuperState;
    private Superstructure.WantedSuperState adaptedWantedSuperState;

    public SetWantedSuperStateCmd(Superstructure superstructure, Superstructure.WantedSuperState wantedSuperState)
    {
        this.superstructure = superstructure;
        this.wantedSuperState = wantedSuperState;
    }

    @Override
    public void initialize()
    {
        adaptedWantedSuperState = wantedSuperState;

        switch(wantedSuperState)
        {
            case SHOOT_FRONT_INTAKING:
            case SHOOT_BACK_INTAKING:
            case SHOOT_DOUBLE_INTAKING:
            case FEED_FRONT_INTAKING:
            case FEED_BACK_INTAKING:
            case FEED_DOUBLE_INTAKING:
            case STAND_BY:
                break;

            case FRONT_INTAKE:
                switch(superstructure.GetWantedSuperState())
                {
                    case BACK_INTAKE:
                        adaptedWantedSuperState = WantedSuperState.DOUBLE_INTAKE;
                        break;

                    case SHOOT:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_FRONT_INTAKING;
                        break;

                    case SHOOT_BACK_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_DOUBLE_INTAKING;
                        break;

                    case FEED_ALLIANCE_ZONE:
                        adaptedWantedSuperState = WantedSuperState.FEED_FRONT_INTAKING;
                        break;

                    case FEED_BACK_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_DOUBLE_INTAKING;
                        break;

                    case PREPARE_SHOOT:
                        adaptedWantedSuperState = WantedSuperState.PREPARE_SHOOT_FRONT_INTAKING;
                        break;

                    case PREPARE_SHOOT_BACK_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.PREPARE_SHOOT_DOUBLE_INTAKING;
                        break;

                    default:
                        break;
                }
                break;

            case BACK_INTAKE:
                switch(superstructure.GetWantedSuperState())
                {
                    case FRONT_INTAKE:
                        adaptedWantedSuperState = WantedSuperState.DOUBLE_INTAKE;
                        break;

                    case SHOOT:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_BACK_INTAKING;
                        break;

                    case SHOOT_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_DOUBLE_INTAKING;
                        break;

                    case FEED_ALLIANCE_ZONE:
                        adaptedWantedSuperState = WantedSuperState.FEED_BACK_INTAKING;
                        break;

                    case FEED_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_DOUBLE_INTAKING;
                        break;

                    case PREPARE_SHOOT:
                        adaptedWantedSuperState = WantedSuperState.PREPARE_SHOOT_BACK_INTAKING;
                        break;

                    case PREPARE_SHOOT_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.PREPARE_SHOOT_DOUBLE_INTAKING;
                        break;

                    default:
                        break;
                }
                break;

            case DOUBLE_INTAKE:
                switch(superstructure.GetWantedSuperState())
                {
                    case SHOOT:
                    case SHOOT_BACK_INTAKING:
                    case SHOOT_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_DOUBLE_INTAKING;
                        break;

                    case FEED_ALLIANCE_ZONE:
                    case FEED_BACK_INTAKING:
                    case FEED_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_BACK_INTAKING;
                        break;

                    case PREPARE_SHOOT:
                    case PREPARE_SHOOT_BACK_INTAKING:
                    case PREPARE_SHOOT_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.PREPARE_SHOOT_DOUBLE_INTAKING;
                        break;

                    default:
                        break;
                }

            case SHOOT:
                switch(superstructure.GetWantedSuperState())
                {
                    case FRONT_INTAKE:
                    case FEED_FRONT_INTAKING:
                    case PREPARE_SHOOT_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_FRONT_INTAKING;
                        break;

                    case BACK_INTAKE:
                    case FEED_BACK_INTAKING:
                    case PREPARE_SHOOT_BACK_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_BACK_INTAKING;
                        break;

                    case DOUBLE_INTAKE:
                    case FEED_DOUBLE_INTAKING:
                    case PREPARE_SHOOT_DOUBLE_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_DOUBLE_INTAKING;
                        break;

                    default:
                        break;
                }
                break;

            case FEED_ALLIANCE_ZONE:
                switch(superstructure.GetWantedSuperState())
                {
                    case FRONT_INTAKE:
                    case SHOOT_FRONT_INTAKING:
                    case PREPARE_SHOOT_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.FEED_FRONT_INTAKING;
                        break;

                    case BACK_INTAKE:
                    case SHOOT_BACK_INTAKING:
                    case PREPARE_SHOOT_BACK_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.FEED_BACK_INTAKING;
                        break;

                    case DOUBLE_INTAKE:
                    case SHOOT_DOUBLE_INTAKING:
                    case PREPARE_SHOOT_DOUBLE_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.FEED_DOUBLE_INTAKING;
                        break;

                    default:
                        break;
                }
                break;

            case PREPARE_SHOOT:
                switch(superstructure.GetWantedSuperState())
                {
                    case FRONT_INTAKE:
                    case FEED_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.PREPARE_SHOOT_FRONT_INTAKING;
                        break;

                    case SHOOT_FRONT_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_FRONT_INTAKING;
                        break;

                    case BACK_INTAKE:
                    case FEED_BACK_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.PREPARE_SHOOT_BACK_INTAKING;
                        break;

                    case SHOOT_BACK_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_BACK_INTAKING;
                        break;

                    case DOUBLE_INTAKE:
                    case FEED_DOUBLE_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.PREPARE_SHOOT_DOUBLE_INTAKING;
                        break;

                    case SHOOT_DOUBLE_INTAKING:
                        adaptedWantedSuperState = WantedSuperState.SHOOT_DOUBLE_INTAKING;
                        break;

                    default:
                        break;
                }
                break;

            case PREPARE_SHOOT_FRONT_INTAKING:
                if(superstructure.GetWantedSuperState() == WantedSuperState.SHOOT_FRONT_INTAKING)
                {
                    adaptedWantedSuperState = WantedSuperState.SHOOT_FRONT_INTAKING;
                }
                break;

            case PREPARE_SHOOT_BACK_INTAKING:
                if(superstructure.GetWantedSuperState() == WantedSuperState.SHOOT_BACK_INTAKING)
                {
                    adaptedWantedSuperState = WantedSuperState.SHOOT_BACK_INTAKING;
                }
                break;

            case PREPARE_SHOOT_DOUBLE_INTAKING:
                if(superstructure.GetWantedSuperState() == WantedSuperState.SHOOT_DOUBLE_INTAKING)
                {
                    adaptedWantedSuperState = WantedSuperState.SHOOT_DOUBLE_INTAKING;
                }
                break;

            default: 
                break;
        }

        superstructure.SetWantedSuperState(adaptedWantedSuperState);
    }

    @Override 
    public boolean isFinished()
    {
        return true;
    }
}
