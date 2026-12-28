package frc.robot.subsystems;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.IntakeConstants.IntakeOptions;

public class Intake extends SubsystemBase{

    private final FlywheelActuator<?> Wheels;
    private final FlywheelActuator<?> Pivot;

    public Intake(FlywheelActuator<?> Wheels,FlywheelActuator<?> Pivot)
    {
        this.Wheels = Wheels;
        this.Pivot = Pivot;
    }

@Override
    public void periodic()
    {
        Wheels.periodic();
        Pivot.periodic();

        Logger.recordOutput("3D_Feild/0_Zero", new Pose3d[] {new Pose3d(0,0,0, new Rotation3d(0, 0, -0))});
        Logger.recordOutput("3D_Feild/1_Intake_Wheels", new Pose3d[] {new Pose3d(0.04445,-0.127,0.6223, new Rotation3d(0, 0, Wheels.getPosition().in(Radians)))});
        Logger.recordOutput("3D_Feild/2_Intake_Pivot", new Pose3d[] {new Pose3d(-0.127,0,0.1143, new Rotation3d(0, Pivot.getPosition().in(Radian), 0))});

        Logger.recordOutput("3D_Feild/0_2022_RobotPose", new Pose3d[] {new Pose3d(3.75,3.25,0.075, new Rotation3d(0, 0, 0))});
        Logger.recordOutput("3D_Feild/1_2022_Turret_Yaw", new Pose3d[] {new Pose3d(-0.0762,0,0, new Rotation3d(0, 0, Wheels.getPosition().in(Radians)))});
        Logger.recordOutput("3D_Feild/2_2022_Turret_Pitch", new Pose3d[] {new Pose3d(-0.0775-0.0975*Math.cos(Wheels.getPosition().in(Radians)),-0.0975*Math.sin(Wheels.getPosition().in(Radians)),0.48, new Rotation3d(0, Pivot.getPosition().in(Radian), Wheels.getPosition().in(Radians)))});
        Logger.recordOutput("3D_Feild/3_2022_Intake", new Pose3d[] {new Pose3d(0.19,0,0.37, new Rotation3d(0, Pivot.getPosition().in(Radian), 0))});
    }

    public Command setSetpoint (IntakeOptions Setpoint) {
    
        return this.run(
            ()-> {

            if(Setpoint == IntakeOptions.STOP) {Wheels.runCoast();}else {Wheels.runVelocity(Setpoint.getWheelsspeed().getSetpoint(), PIDSlot.SLOT_3);}

            Pivot.runUnprofiledPosition(Setpoint.getPivotangle().getSetpoint(), PIDSlot.SLOT_0);
            
            }
        ).withName("Go to " + Setpoint);
    }

    public Command setPoint (Angle target){
        return this.run(
            ()-> {

                Wheels.runUnprofiledPosition(target,PIDSlot.SLOT_0);

            }
        ).withName("Go to" + target.in(Rotations));

    }

}
