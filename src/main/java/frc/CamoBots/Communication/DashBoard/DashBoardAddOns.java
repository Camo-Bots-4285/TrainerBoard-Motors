package frc.CamoBots.Communication.DashBoard;

import java.util.List;

//import com.pathplanner.lib.util.PathPlannerLogging;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.util.Color;

import org.littletonrobotics.junction.Logger;

public class DashBoardAddOns {

    /**
     * Initialize PathPlanner logging callbacks.
     * Replaces the old Field2d / SmartDashboard implementation.
     */
    public static void FieldDisplay_int() {

        //// Log active PathPlanner path
        // PathPlannerLogging.setLogActivePathCallback(poses ->
        //     Logger.recordOutput(
        //         "Field/ActivePath",
        //         poses.toArray(Pose2d[]::new)
        //     )
        // );

        // // Log target robot pose
        // PathPlannerLogging.setLogTargetPoseCallback(pose ->
        //     Logger.recordOutput("Field/TargetPose", pose)
        // );

        // // Log current PathPlanner robot pose
        // PathPlannerLogging.setLogCurrentPoseCallback(pose ->
        //     Logger.recordOutput("Field/PathPlannerPose", pose)
        // );
    }

    /**
     * Display a color as a hex string in AdvantageKit.
     */
    public void Color_display(String identificationName, Color displayColor) {
        Logger.recordOutput(
            "Color/" + identificationName,
            displayColor.toHexString()
        );
    }

    /**
     * Log swerve module angles, velocities, and robot heading.
     *
     * m_moduleArray:
     * [FL angle, FL velocity, FR angle, FR velocity,
     *  BL angle, BL velocity, BR angle, BR velocity]
     *
     * m_poseArray:
     * [x, y, headingDegrees]
     */
    public static void Swerve_display(
        String swerveInput,
        double[] m_moduleArray,
        double[] m_poseArray
    ) {
        if (m_moduleArray == null || m_moduleArray.length < 8 ||
            m_poseArray == null || m_poseArray.length < 3) {
            return;
        }

        String key = "Swerve Drive/" + swerveInput;

        Logger.recordOutput(key + "/ModuleStates", m_moduleArray);
        Logger.recordOutput(key + "/RobotPose",
            new Pose2d(
                m_poseArray[0],
                m_poseArray[1],
                Rotation2d.fromDegrees(m_poseArray[2])
            )
        );

        Logger.recordOutput(key + "/RobotAngleDegrees", m_poseArray[2]);
        Logger.recordOutput(key + "/RobotAngleRadians",
            Math.toRadians(m_poseArray[2])
        );
    }

    /**
     * Update robot pose from [x, y, headingDegrees].
     */
    public static void FieldDisplay_UpdateRobotPose(double[] poseArray) {
        if (poseArray == null || poseArray.length < 3) {
            System.err.println("Pose array must contain [x, y, headingDegrees]");
            return;
        }

        Logger.recordOutput(
            "Field/RobotPose",
            new Pose2d(
                poseArray[0],
                poseArray[1],
                Rotation2d.fromDegrees(poseArray[2])
            )
        );
    }

    /**
     * Clear tracked PathPlanner field objects.
     */
    public static void FieldDisplay_clear() {
        Logger.recordOutput("Field/ActivePath", new Pose2d[] {});
        Logger.recordOutput("Field/TargetPose", new Pose2d());
        Logger.recordOutput("Field/PathPlannerPose", new Pose2d());
    }

}
