package frc.robot.subsystems;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.command2.SubsystemBase;

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.robot.Constants.DoubleMotorConstants;
import frc.robot.Constants.DoubleMotorConstants.Setpoint;


public class DoubleMotor extends SubsystemBase {

    private final FlywheelActuator<?> io;

    public DoubleMotor(FlywheelActuator<?> io)
    {
        this.io = io;
    }

    @Override
    public void periodic()
    {
        io.periodic();
        Logger.recordOutput("3D_Feild/2_DoubleMotor", new Pose3d[] {new Pose3d(-0.127,0,0.1143, new Rotation3d(0, io.getPosition().in(Radian), 0))});
    }
       

    public Command setSetpoint(Setpoint setpoint)
    {
        return this.runOnce(
            () -> io.runPosition(setpoint.getSetpoint(), PIDSlot.SLOT_0))
            .withName("Go To "  + setpoint.name() + " Setpoint");
    };

    // public boolean nearGoal(Angle targetPosition)
    // {
    //     return io.nearGoal(targetPosition, DoubleMotorConstants.ANGLE_TOLERANCE);
    // }

    // public Command waitUntilGoalCommand(Angle position)
    // {
    //     return Commands.waitUntil(() -> {
    //         return nearGoal(position);
    //     });
    // }

    // public Command setGoalCommandWithWait(Setpoint setpoint)
    // {
    //     // return waitUntilGoalCommand(setpoint.getSetpoint())
    //     //     .deadlineFor(setSetpoint(setpoint))
    //     //     .withName("Go To " + setpoint.toString() + " Setpoint with wait");

    //     return setSetpoint(setpoint)
    //     .until( ()-> nearGoal(setpoint.getSetpoint()))
    //     .withName("Go To " + setpoint.toString() + " Setpoint with wait");
    // }

    private double startTime;
    public Command setWiggle() {

        return new FunctionalCommand(
            // init: runs ONCE at command start
            () -> {
                startTime = Timer.getMonotonicTimestamp();    // store starting offset
            },
    
            // execute: runs repeatedly
            () -> {
                double t = Timer.getMonotonicTimestamp() - startTime; // <-- zeroed time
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

    public AngularVelocity getVelocity()
    {
        return io.getVelocity();
    }

    public void close()
    {
        io.close();
    }

}
