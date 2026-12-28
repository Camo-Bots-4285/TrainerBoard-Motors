package frc.robot.subsystems;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.robot.Constants.SingleMotorConstants;
import frc.robot.Constants.SingleMotorConstants.Setpoint;

public class SingleMotor extends SubsystemBase {

    private final FlywheelActuator<?> io;

    public SingleMotor(FlywheelActuator<?> io)
    {
        this.io = io;
    }

    @Override
    public void periodic()
    {

        io.periodic();
        Logger.recordOutput("3D_Feild/0_Zero", new Pose3d[] {new Pose3d(0,0,0, new Rotation3d(0, 0, -0))});
        Logger.recordOutput("3D_Feild/1_SingleWheel", new Pose3d[] {new Pose3d(0.04445,-0.127,0.6223, new Rotation3d(0, 0, io.getPosition().in(Radians)))});
        
    }
       
    public Command setVelocity(Setpoint setpoint)
    {

        return this.run(
            () -> io.runVelocity(setpoint.getSetpoint(),
                SingleMotorConstants.ACCELERATION, PIDSlot.SLOT_1))
            .withName("Go To "  + setpoint.name() + " Setpoint - "+setpoint.getSetpoint().in(RotationsPerSecond));
            
    }; 
    public Command setSetpoint(Angle postion)
    {
        return this.runOnce(
            () -> io.runPosition(postion, PIDSlot.SLOT_0))
            .withName("Go To "  + postion.in(Rotation) + " Setpoint");
    };

    public AngularVelocity getVelocity()
    {
        return io.getVelocity();
    }

    public void close()
    {
        io.close();
    }

}
