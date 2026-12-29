
package frc.robot.opmodes;

import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

import frc.robot.Robot;

@Autonomous(name = "Competition Auto", group = "Competition")
public class AutonomousMode extends PeriodicOpMode {

    private final Robot robot;
    private Command autonomousCommand;

    public AutonomousMode(Robot robot) {
        this.robot = robot;
    }

    @Override
    public void start() {

        // Log selected dashboard values
        // These preserve your existing AdvantageKit logging.

        // Logger.recordOutput(
        //     "Robot/In_Use",
        //     ElasticDisplay.mChooser_Robot.getSelected()
        // );

        // Logger.recordOutput(
        //     "Robot/Battery",
        //     ElasticDisplay.mChooser_Battery.getSelected()
        // );

        // Logger.recordOutput(
        //     "Robot/Auto",
        //     ElasticDisplay.mChooser_Auto.getSelected()
        // );

        // Enable this if you want to schedule your selected auto:
        //
        autonomousCommand =
            robot.getRobotContainer().getAutonomousCommand();
        
        if (autonomousCommand != null) {
            Scheduler.getDefault().schedule(autonomousCommand);
        }
    }

    @Override
    public void periodic() {
        // Autonomous periodic logic
    }

    @Override
    public void end() {
        if (autonomousCommand != null) {
            Scheduler.getDefault().cancel(autonomousCommand);
        }
    }
}
