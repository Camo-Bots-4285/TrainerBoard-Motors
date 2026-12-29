package frc.robot.HumanInterface;

import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

import frc.CamoBots.Communication.DashBoard.DashBoardAddOns;

/**
 * ElasticDisplay
 *
 * Holds selectable options and telemetry published
 * to the Elastic dashboard.
 *
 * WPILib 2027 replacement for SendableChooser
 * and SmartDashboard.
 */
public class ElasticDisplay {

    // --------------------------------------------------
    // Selectable dashboard options
    // --------------------------------------------------

    public static final Selectable<String> mChooser_Robot =
            new Selectable<>();

    public static final Selectable<String> mChooser_Battery =
            new Selectable<>();

    public static final Selectable<String> mChooser_Auto =
            new Selectable<>();

    /**
     * Constructor initializes dashboard selections
     * and custom Elastic widgets.
     */
    public ElasticDisplay() {

        // ==============================================
        // ROBOT SELECTION
        // ==============================================

        mChooser_Robot.addDefault(
                "Please Select Robot",
                "Someone Forgot Sorry :("
        );

        mChooser_Robot.add(
                "Comp_Robot",
                "Competition_Robot"
        );

        mChooser_Robot.add(
                "Robot_2",
                "Robot_2"
        );

        mChooser_Robot.add(
                "Robot_3",
                "Robot_3"
        );

        Tunables.publish("Robot/CurrentRobot", mChooser_Robot);


        // ==============================================
        // BATTERY SELECTION
        // ==============================================

        mChooser_Battery.addDefault(
                "Please Select Battery",
                "Someone Forgot Sorry :("
        );

        mChooser_Battery.add(
                "3_Orange_2022",
                "3_Orange_2022"
        );

        mChooser_Battery.add(
                "__Yellow_2022",
                "__Yellow_2022"
        );

        mChooser_Battery.add(
                "6_Red_2023",
                "6_Red_2023"
        );

        Tunables.publish("Robot/CurrentBattery", mChooser_Battery);


        // ==============================================
        // AUTONOMOUS SELECTION
        // ==============================================

        mChooser_Auto.addDefault(
                "Please Select Auto",
                "Default"
        );

        mChooser_Auto.add(
                "Custom",
                "Custom"
        );

        mChooser_Auto.add(
                "Square",
                "Square"
        );

        mChooser_Auto.add(
                "CurveTest",
                "CurveTest"
        );

        Tunables.publish("Robot/CurrentAuto", mChooser_Auto);


        // ==============================================
        // CUSTOM ELASTIC WIDGETS
        // ==============================================

        DashBoardAddOns.FieldDisplay_int();

        DashBoardAddOns.FieldDisplay_clear();

        //Add a photo as a camera stream updates every 5 sec
       //System.loadLibrary(Core.NATIVE_LIBRARY_NAME);
       //new StaticImageStream("LogoImage", "/home/lvuser/deploy/logo.jpg", 640, 480);

    }


    /**
     * Periodic telemetry updates.
     */
    public void periodic() {

        // Publish current selections for AdvantageScope
        // and other telemetry consumers.

        Telemetry.log(
                "Robot/SelectedRobot",
                mChooser_Robot.getSelected()
        );

        Telemetry.log(
                "Robot/SelectedBattery",
                mChooser_Battery.getSelected()
        );

        Telemetry.log(
                "Robot/SelectedAuto",
                mChooser_Auto.getSelected()
        );

    }
}
