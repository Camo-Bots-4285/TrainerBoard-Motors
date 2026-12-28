// package frc.CamoBots.Rev_Hardware.Sencors;

// import org.wpilib.command2.SubsystemBase;

// //import com.revrobotics.*;
// // import com.revrobotics.Rev2mDistanceSensor.Port;
// // import com.revrobotics.Rev2mDistanceSensor.RangeProfile;

// // import com.revrobotics.REV_Sencor_Distance.*;


// public class REV_Sencor_Distance extends SubsystemBase{
// //     private Rev2mDistanceSensor distSens;

// //     public REV_Sencor_Distance(
// //        RangeProfile rnage
        
// //     ){
// //         distSens = new Rev2mDistanceSensor(Port.kOnboard);
// //         distSens.setAutomaticMode(true);
// //         distSens.setEnabled(true);
// // }

// // public void setState(boolean SetOn){
// //     distSens.setEnabled(SetOn);
// // }


// }

// // /*----------------------------------------------------------------------------*/
// // /* Copyright (c) 2017-2018 FIRST. All Rights Reserved.                        */
// // /* Open Source Software - may be modified and shared by FRC teams. The code   */
// // /* must be accompanied by the FIRST BSD license file in the root directory of */
// // /* the project.                                                               */
// // /*----------------------------------------------------------------------------*/

// // package frc.robot;

// // import org.wpilib.IterativeRobot;
// // import org.wpilib.smartdashboard.SendableChooser;
// // import org.wpilib.telemetry.Telemetry;
// import org.wpilib.tunable.Tunable;
// import org.wpilib.tunable.Selectable;

// // import com.revrobotics.*;
// // import com.revrobotics.Rev2mDistanceSensor.Port;
// // import com.revrobotics.Rev2mDistanceSensor.RangeProfile;

// // public class Robot extends IterativeRobot {
// //   private static final String profileDefault = "Default";
// //   private static final String highSpeed = "High Speed";
// //   private static final String highAccuracy = "High Accuracy";
// //   private static final String longRange = "Long Range";
// //   private String m_profileSelected;
// //   private final SendableChooser<String> m_chooser = new SendableChooser<>();

// //   private Rev2mDistanceSensor distSens;

// //   @Override
// //   public void robotInit() {
// //     m_chooser.setDefaultOption("Default", profileDefault);
// //     m_chooser.addOption("High Speed", highSpeed);
// //     m_chooser.addOption("High Accuracy", highAccuracy);
// //     m_chooser.addOption("Long Range", longRange);
// //     SmartDashboard.putData("Profile", m_chooser);

// //     distSens = new Rev2mDistanceSensor(Port.kOnboard);
// //   }

// //   @Override
// //   public void disabledStart() {
// //     distSens.setEnabled(false);
// //   }

// //   @Override
// //   public void teleopStart() {
// //     distSens.setAutomaticMode(true);
// //     distSens.setEnabled(true);
// //   }

// //   @Override
// //   public void robotPeriodic() {
// //     m_profileSelected = m_chooser.getSelected();

// //     /**
// //      * The sensor range profile can be set when the sensor is disabled or in automatic mode.
// //      * 
// //      * If in automatic mode, the current measurement must finish before the background thread
// //      * can change the profile.
// //      * 
// //      * Each profile is a tradeoff between accuracy, speed and range. Refer to the VL53L0X
// //      * datasheet for specific tolerances of each mode.
// //      */
// //     switch (m_profileSelected) {
// //       case highSpeed:
// //         distSens.setRangeProfile(RangeProfile.kHighSpeed);
// //         break;
// //       case highAccuracy:
// //         distSens.setRangeProfile(RangeProfile.kHighAccuracy);
// //         break;
// //       case longRange:
// //         distSens.setRangeProfile(RangeProfile.kLongRange);
// //         break;
// //       default:
// //         distSens.setRangeProfile(RangeProfile.kDefault);
// //         break;
// //     }

// //     boolean isValid = distSens.isRangeValid();
// //     Telemetry.log("Valid", isValid);
// //     if(isValid) {
// //       Telemetry.log("Range", distSens.getRange());
// //       Telemetry.log("Timestamp", distSens.getTimestamp());
// //     }
// //   }

// //   @Override
// //   public void autonomousStart() {}

// //   @Override
// //   public void autonomousPeriodic() {}

// //   @Override
// //   public void teleopPeriodic() {}

// //   @Override
// //   public void utilityPeriodic() {}
// // }
