
package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import org.littletonrobotics.junction.Logger;
<<<<<<< Updated upstream

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
=======
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
>>>>>>> Stashed changes

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.mechanisms.flywheel.FlywheelMechanism;
import frc.lib.util.LoggerHelper;
import frc.robot.Constants.SingleMotorConstants;
import frc.robot.Constants.SingleMotorConstants.Setpoint;

public class SingleMotor implements Mechanism, AutoCloseable {

    private final FlywheelMechanism<?> io;

<<<<<<< Updated upstream
    public SingleMotor(FlywheelMechanism<?> io)
    {
=======
    public SingleMotor(FlywheelActuator<?> io) {
>>>>>>> Stashed changes
        this.io = io;
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

<<<<<<< Updated upstream
    @Override
    public void periodic()
    {
        LoggerHelper.recordCurrentCommand(SingleMotorConstants.NAME, this);
=======
    public void periodic() {
>>>>>>> Stashed changes
        io.periodic();

        Logger.recordOutput("3D_Feild/0_Zero",
            new Pose3d[] {new Pose3d(0, 0, 0, new Rotation3d(0, 0, 0))});

        Logger.recordOutput("3D_Feild/1_SingleWheel",
            new Pose3d[] {
                new Pose3d(0.04445, -0.127, 0.6223,
                    new Rotation3d(0, 0, io.getPosition().in(Radians)))
            });
    }

    public Command setVelocity(Setpoint setpoint) {
        return this.run(c ->
            io.runVelocity(setpoint.getSetpoint(),
                SingleMotorConstants.ACCELERATION, PIDSlot.SLOT_1)
        ).named("Go To " + setpoint.name() + " Setpoint - "
            + setpoint.getSetpoint().in(RotationsPerSecond));
    }

    public Command setSetpoint(Angle position) {
        return this.run(c ->
            io.runPosition(position, PIDSlot.SLOT_0)
        ).named("Go To " + position.in(Rotations) + " Setpoint");
    }

    public AngularVelocity getVelocity() {
        return io.getVelocity();
    }

    @Override
    public void close() {
        io.close();
    }
}
