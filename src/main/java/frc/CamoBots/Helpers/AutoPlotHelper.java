package frc.CamoBots.Helpers;

import java.util.ArrayList;
import java.util.List;

// import com.pathplanner.lib.commands.PathPlannerAuto;
// import com.pathplanner.lib.path.PathPlannerPath;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.littletonrobotics.junction.Logger;

import frc.CamoBots.Communication.DigitalButtons.CustomAutoBuilder;

public class AutoPlotHelper {

    // AdvantageKit log paths for AdvantageScope field visualization
    private static final String AUTO_KEY = "AutoPreview/PlottedAuto";
    private static final String PATH_KEY = "AutoPreview/PlottedPath";
    private static final String ROBOT_KEY = "AutoPreview/RobotPose";

    /**
     * Initialize auto plotting.
     */
    public static void init() {
        Logger.recordOutput(AUTO_KEY, new Pose2d[] {});
        Logger.recordOutput(PATH_KEY, new Pose2d[] {});
        Logger.recordOutput(ROBOT_KEY, new Pose2d());
    }

    /**
     * Plot either a PathPlanner auto or custom button sequence.
     */
    public static void plotAutoOrCustom(String selectedAutoName, CustomAutoBuilder customButtons) {
        if (!"Custom".equalsIgnoreCase(selectedAutoName)) {
            plotAuto(selectedAutoName);
        } else {
            plotCustomAuto(customButtons);
        }
    }

    /** Plot all paths inside a PathPlanner auto file. */
    public static void plotAuto(String autoName) {
        // try {
        //     List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(autoName);
        //     List<Pose2d> poses = new ArrayList<>();

        //     for (PathPlannerPath path : paths) {
        //         poses.addAll(path.getPathPoses());
        //     }

        //     Logger.recordOutput(AUTO_KEY, poses.toArray(Pose2d[]::new));

        // } catch (Exception e) {
        //     System.err.println("Failed to load or parse auto: " + autoName);
        //     e.printStackTrace();
        // }
    }

    /** Get poses from a single PathPlanner path by name. */
    private static List<Pose2d> getPathPoses(String pathName) {
        // try {
        //     PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
        //     return path.getPathPoses();
        // } catch (Exception e) {
            // System.err.println("Failed to load path: " + pathName);
            // e.printStackTrace();
            return new ArrayList<>();
       // }
    }

    /** Plot a single path by name. */
    public static void plotPath(String pathName) {
        List<Pose2d> poses = getPathPoses(pathName);
        Logger.recordOutput(PATH_KEY, poses.toArray(Pose2d[]::new));
    }

    /** Plot a custom auto sequence from button selections. */
    private static void plotCustomAuto(CustomAutoBuilder customButtons) {
        List<String> pathNames =
            CustomAutoBuilder.buildPathSequence(customButtons.getSelectedButtonNames());

        List<Pose2d> allPoses = new ArrayList<>();

        for (String pathName : pathNames) {
            allPoses.addAll(getPathPoses(pathName));
        }

        Logger.recordOutput(AUTO_KEY, allPoses.toArray(Pose2d[]::new));
    }

    /** Clear all plotted poses. */
    public static void clear() {
        Logger.recordOutput(AUTO_KEY, new Pose2d[] {});
        Logger.recordOutput(PATH_KEY, new Pose2d[] {});
    }

    /** Update robot pose on the AdvantageScope field. */
    public static void updateRobotPose(double[] poseArray) {
        if (poseArray != null && poseArray.length >= 3) {
            Logger.recordOutput(
                ROBOT_KEY,
                new Pose2d(
                    poseArray[0],
                    poseArray[1],
                    Rotation2d.fromDegrees(poseArray[2])
                )
            );
        }
    }
}
