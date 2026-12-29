package frc.robot.HumanInterface.StateMachine;

import java.util.function.Supplier;

<<<<<<< Updated upstream
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
=======
import org.wpilib.command3.Command;
>>>>>>> Stashed changes


/**
 * State_Double:
 * 
 * Concrete State implementation controlling a Neo_Single subsystem.
 * Defines commands triggered by joystick buttons in this "Double" state.
 * 
 * Currently, only Button 1 triggers a command; all other buttons do nothing.
 * 
 * Extend or customize this class to add more button commands or behaviors.
 */
public class State_Double extends State_Template {

    public State_Double(StateManager stateManager) {
        super(stateManager);
    }

    @Override
    public String Current_State() {
        return "Double state";  // Returns the name of this state
    }

    @Override
    public Command OnSwitchCommand() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");  // No special action on state switch
    }

    @Override
    public Command Button_1() {
        // Return Zero command wrapped by helper to check validity
        return   Command.noRequirements(coroutine -> {}).named("No Command");
    }

    // All other buttons currently have no associated commands and return no-ops
    @Override
    public Command Button_2() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_3() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_4() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_5() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_6() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_7() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_8() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_9() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_10() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_11() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

    @Override
    public Command Button_12() {
        return  Command.noRequirements(coroutine -> {}).named("No Command");
    }

}
