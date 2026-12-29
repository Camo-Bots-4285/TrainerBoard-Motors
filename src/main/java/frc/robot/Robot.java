// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;

import org.wpilib.command3.Scheduler;
import org.wpilib.system.Timer;

import frc.CamoBots.Logger.AdvantageKitLogger;
import frc.robot.Constants.Ports;

public class Robot extends LoggedOpModeRobot {

    private RobotContainer m_robotContainer;

    public static double Time;

    public double autoStartTime;
    public double autoTime;
    public double teleOpStartTime;
    public double teleOpTime;

    private CommandScheduler m_commandScheduler;

    public Robot() {

        // Initialize AdvantageKit logger
        AdvantageKitLogger.initialize(this, Ports.REV_pdh.id());

        // Create RobotContainer after logger initialization
        m_robotContainer = new RobotContainer();

        // Initialize command scheduler
        m_commandScheduler = CommandScheduler.getInstance();

        // Silence joystick warning when not on a real robot
        //DriverStation.silenceJoystickConnectionWarning(!isReal());

        // Warm up PathPlanner pathfinding
        // Uncomment after restoring the correct PathPlanner import:
        // PathfindingCommand.warmupCommand().schedule();
    }

    @Override
    public void robotPeriodic() {

        // Run command scheduler every robot loop
        m_commandScheduler.run();

        // Log match time
        Logger.recordOutput("Robot/Time", Timer.getMatchTime());
    }

    @Override
    public void disabledStart() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledEnd() {}

    @Override
    public void simulationPeriodic() {}

    // Allows OpModes to access the RobotContainer
    public RobotContainer getRobotContainer() {
        return m_robotContainer;
    }
}