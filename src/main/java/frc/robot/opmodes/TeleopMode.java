
package frc.robot.opmodes;

import org.wpilib.opmode.Teleop;
import org.wpilib.opmode.PeriodicOpMode;

import org.wpilib.command2.CommandScheduler;

import frc.robot.Robot;

@Teleop(name = "Competition Teleop", group = "Competition")
public class TeleopMode extends PeriodicOpMode {

    private final Robot robot;

    public TeleopMode(Robot robot) {
        this.robot = robot;
    }

    @Override
    public void start() {

        // Schedule initial commands
        robot.getRobotContainer().scheduleInitialCommands();
    }

    @Override
    public void periodic() {
        // Driver controls are handled by subsystems
        // and the CommandScheduler.
    }

    @Override
    public void end() {

        // Cancel any remaining commands when teleop ends
        CommandScheduler.getInstance().cancelAll();
    }
}
