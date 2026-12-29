package frc.robot.subsystems;

import static org.wpilib.units.Units.*;

import java.util.function.Supplier;


import org.wpilib.units.measure.Angle;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.actuators.flywheel.FlywheelActuator;


public class Turret implements Mechanism, AutoCloseable{

    private final FlywheelActuator<?> Yaw;
    private final FlywheelActuator<?> Pitch;

    public Turret(FlywheelActuator<?> Yaw, FlywheelActuator<?> Pitch)
    {
        this.Yaw = Yaw;
        this.Pitch = Pitch;

        Scheduler.getDefault().addPeriodic(this::periodic);
    }


    public void periodic()
    {
        Yaw.periodic();
        Pitch.periodic();

    }

    public Command setPoint (Angle target){
        return this.run(
            c-> {
                while(true){
                Yaw.runUnprofiledPosition(target,PIDSlot.SLOT_0);
                c.yield();
                }

            }
        ).named("Go to" + target.in(Rotations));
    }

    public Angle turretFilter (Angle rawAngle){
        Angle Wrap = Degrees.of(rawAngle.in(Degrees) % 360) ;

        if(Wrap.in(Degrees) < 0 ) {
        //Wrap.plus(Degrees.of(360));
        Wrap = Degrees.of(Wrap.in(Degrees) + 360) ;
        }
        System.out.println(Wrap.toString());

        return Wrap;
    }



    public Command setAim(Supplier<Angle> rawPitch, Supplier<Angle> rawYaw){


        return this.run(
            c-> {
                while(true){
                    Angle Yaw_ = turretFilter(rawYaw.get());
                    Angle Pitch_ = rawPitch.get();

                    Yaw.runUnprofiledPosition(Yaw_, PIDSlot.SLOT_0);
                    Pitch.runUnprofiledPosition(Pitch_, PIDSlot.SLOT_0);
                    c.yield();
                }
            }

        ).named("SetAim");
    }

    /** Closes all underlying actuators and releases resources. */

    public void close() {
        Yaw.close();
        Pitch.close();
    }

}