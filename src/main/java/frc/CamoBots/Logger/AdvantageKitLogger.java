package frc.CamoBots.Logger;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;

import frc.robot.Robot;
import frc.robot.Constants;
import frc.robot.Constants.BuildConstants;

public class AdvantageKitLogger {

    private static PowerDistribution m_pdh;

    /**
     * Initializes AdvantageKit logging with metadata, data receivers,
     * replay configuration, and REV power distribution logging.
     *
     * @param m_robot Robot instance
     * @param REV_PDM_ID REV PDH CAN ID
     */
    public static void initialize(Robot m_robot, int REV_PDM_ID) {

        // Metadata
        Logger.recordMetadata("Code_ProjectName", BuildConstants.PROJECT_NAME);
        Logger.recordMetadata("Code_Version", BuildConstants.VERSION);
        Logger.recordMetadata("Code_BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("Git_Version_Changed", BuildConstants.GIT_REVISION);
        Logger.recordMetadata("Git_Branch", BuildConstants.GIT_BRANCH);

        switch (BuildConstants.DIRTY) {
            case 0 -> Logger.recordMetadata("GitDirty", "All changes committed");
            case 1 -> Logger.recordMetadata("GitDirty", "Uncommitted changes");
            default -> Logger.recordMetadata("GitDirty", "Unknown");
        }

        // Set up data receivers & replay source
        switch (Constants.currentMode) {
            case REAL -> {
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());

                // REV Power Distribution logging
                m_pdh = new PowerDistribution(
                    CANPort.CAN_S0,
                    REV_PDM_ID,
                    PowerDistribution.ModuleType.REV
                );
                Logger.enablePowerDistributionLogging(m_pdh);
            }

            case SIM -> {
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
            }

            case REPLAY -> {
                m_robot.setUseTiming(false);
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(
                    LogFileUtil.addPathSuffix(logPath, "_sim")
                ));
            }
        }

        Logger.start();
    }

    public static PowerDistribution getPDH() {
        return m_pdh;
    }
}
