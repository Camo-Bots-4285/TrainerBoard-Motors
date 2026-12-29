package frc.robot.HumanInterface.StateMachine;

import java.util.function.Supplier;

<<<<<<< Updated upstream
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
=======
import org.wpilib.command3.Command;
>>>>>>> Stashed changes


/**
 * State_Single:
 * 
 * A concrete implementation of State for controlling a single Neo_Single subsystem.
 * Only Button 1 triggers an action; others do nothing by default.
 */
public class State_Single extends State_Template {

    //private Command longcommand;

    public State_Single(StateManager stateManager) {
        super(stateManager);

        //this.longcommand= new ToPose(0, 0, 0);
    }

    @Override
    public String Current_State() {
        return "Single state"; // State name
    }

    @Override
    public Command OnSwitchCommand() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No action on switch
    }

    @Override
    public Command Button_1() {
        return   Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_2() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_3() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_4() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_5() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_6() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_7() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_8() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_9() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_10() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_11() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }

    @Override
    public Command Button_12() {
        return  Command.noRequirements(coroutine -> {}).named("No Command"); // No command
    }
}
