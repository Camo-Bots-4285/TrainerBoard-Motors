
package frc.robot.subsystems;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.system.Timer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.robot.Constants.DoubleMotorConstants;
import frc.robot.Constants.DoubleMotorConstants.Setpoint;

public class DoubleMotor implements Mechanism, AutoCloseable {

    private final FlywheelActuator<?> io;

    public DoubleMotor(FlywheelActuator<?> io) {
        this.io = io;
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    public void periodic() {
        io.periodic();

        Logger.recordOutput("3D_Feild/2_DoubleMotor",
            new Pose3d[] {
                new Pose3d(-0.127, 0, 0.1143,
                    new Rotation3d(0, io.getPosition().in(Radians), 0))
            });
    }

    public Command setSetpoint(Setpoint setpoint) {
        return this.run(c -> {
                while(true){
                    io.runPosition(setpoint.getSetpoint(), PIDSlot.SLOT_0);
                    c.yield();

                }
            }
        ).named("Go To " + setpoint.name() + " Setpoint");
    }

    public Command setWiggle() {
        return this.run(c -> {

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

    @Override
    public void close() {
        io.close();
    }
}