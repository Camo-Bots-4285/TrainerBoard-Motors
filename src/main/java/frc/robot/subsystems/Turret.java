package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import java.util.function.Supplier;


<<<<<<< Updated upstream
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.mechanisms.flywheel.FlywheelMechanism;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.LoggerHelper;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.DoubleMotorConstants.Setpoint;
import frc.robot.Constants.IntakeConstants.IntakeOptions;
=======
import org.wpilib.units.measure.Angle;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.actuators.flywheel.FlywheelActuator;
>>>>>>> Stashed changes


public class Turret implements Mechanism, AutoCloseable{

    private final FlywheelMechanism<?> Yaw;
    private final FlywheelMechanism<?> Pitch;

    public Turret(FlywheelMechanism<?> Yaw,FlywheelMechanism<?> Pitch)
    {
        this.Yaw = Yaw;
        this.Pitch = Pitch;

        Scheduler.getDefault().addPeriodic(this::periodic);
    }


    public void periodic()
    {
        LoggerHelper.recordCurrentCommand(IntakeConstants.NAME, this);
        Yaw.periodic();
        Pitch.periodic();

            }

   
public Command setPoint (Angle target){
 return this.run(
    c-> {

        Yaw.runUnprofiledPosition(target,PIDSlot.SLOT_0);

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

            Angle Yaw_ = turretFilter(rawYaw.get());
            Angle Pitch_ = rawPitch.get();

           Yaw.runUnprofiledPosition(Yaw_, PIDSlot.SLOT_0);
            Pitch.runUnprofiledPosition(Pitch_, PIDSlot.SLOT_0);

        }



    ).named("SetAim");

}

    /** Closes all underlying actuators and releases resources. */
    @Override
    public void close() {
        Yaw.close();
        Pitch.close();
    }

}
