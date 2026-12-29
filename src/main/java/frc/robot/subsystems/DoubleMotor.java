
package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import org.littletonrobotics.junction.Logger;
<<<<<<< Updated upstream

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
=======
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.system.Timer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
>>>>>>> Stashed changes

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.mechanisms.flywheel.FlywheelMechanism;
import frc.lib.util.LoggerHelper;

import frc.robot.Constants.DoubleMotorConstants;
import frc.robot.Constants.DoubleMotorConstants.Setpoint;

public class DoubleMotor implements Mechanism, AutoCloseable {

    private final FlywheelMechanism<?> io;

<<<<<<< Updated upstream
    public DoubleMotor(FlywheelMechanism<?> io)
    {
=======
    public DoubleMotor(FlywheelActuator<?> io) {
>>>>>>> Stashed changes
        this.io = io;
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

<<<<<<< Updated upstream
    @Override
    public void periodic()
    {
        LoggerHelper.recordCurrentCommand(DoubleMotorConstants.NAME, this);
=======
    public void periodic() {
>>>>>>> Stashed changes
        io.periodic();

        Logger.recordOutput("3D_Feild/2_DoubleMotor",
            new Pose3d[] {
                new Pose3d(-0.127, 0, 0.1143,
                    new Rotation3d(0, io.getPosition().in(Radians), 0))
            });
    }

    public Command setSetpoint(Setpoint setpoint) {
        return this.run(c ->
            io.runPosition(setpoint.getSetpoint(), PIDSlot.SLOT_0)
        ).named("Go To " + setpoint.name() + " Setpoint");
    }

    private double startTime;

<<<<<<< Updated upstream
        return new FunctionalCommand(
            // init: runs ONCE at command start
            () -> {
                startTime = Timer.getFPGATimestamp();    // store starting offset
            },
    
            // execute: runs repeatedly
            () -> {
                double t = Timer.getFPGATimestamp() - startTime; // <-- zeroed time
                double center = (DoubleMotorConstants.MIN_ANGLE.in(Rotation) +
                                    DoubleMotorConstants.MAX_ANGLE.in(Rotation)) / 2;
                double amp = (-DoubleMotorConstants.MIN_ANGLE.in(Rotation) +
                                    DoubleMotorConstants.MAX_ANGLE.in(Rotation)) / 2;                    
    
                double position = amp * -Math.cos(t/15%(2*Math.PI)) + center;
    
                io.runPosition(
                    Rotation.of(position),
                    PIDSlot.SLOT_0
                );
            },
    
            // end: runs ONCE when the command is interrupted or finishes
            (interrupted) -> {
                // Optional: stop servo or go to neutral
                // io.runPosition(Rotation.of(variation), ...);
            },
    
            // isFinished: normally false → runs until interrupted
            () -> false,
    
            this // subsystem requirement
        ).withName("Servo Wiggle");
    }
=======
public Command setWiggle() {
    return this.run(c -> {
>>>>>>> Stashed changes

        double startTime = Timer.getMonotonicTimestamp();

        while (true) {
            double t = Timer.getMonotonicTimestamp() - startTime;

            double min = DoubleMotorConstants.MIN_ANGLE.in(Rotations);
            double max = DoubleMotorConstants.MAX_ANGLE.in(Rotations);

            double center = (min + max) / 2.0;
            double amp = (max - min) / 2.0;

            double position = center - amp * Math.cos(t / 15.0 % (2 * Math.PI));

            io.runPosition(Rotations.of(position), PIDSlot.SLOT_0);

            c.yield();
        }

    }).named("Servo Wiggle");
}

    public AngularVelocity getVelocity() {
        return io.getVelocity();
    }

    @Override
    public void close() {
        io.close();
    }
}
