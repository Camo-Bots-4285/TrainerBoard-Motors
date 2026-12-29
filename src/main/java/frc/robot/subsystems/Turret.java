package frc.robot.subsystems;

import static org.wpilib.units.Units.*;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;

import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.lib.util.LoggedTunableNumber;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.DoubleMotorConstants.Setpoint;
import frc.robot.Constants.IntakeConstants.IntakeOptions;

public class Turret extends SubsystemBase{

    private final FlywheelActuator<?> Yaw;
    private final FlywheelActuator<?> Pitch;

    public Turret(FlywheelActuator<?> Yaw, FlywheelActuator<?> Pitch)
    {
        this.Yaw = Yaw;
        this.Pitch = Pitch;
    }

@Override
    public void periodic()
    {

        Yaw.periodic();
        Pitch.periodic();

            }

   
public Command setPoint (Angle target){
 return this.run(
    ()-> {

        Yaw.runUnprofiledPosition(target,PIDSlot.SLOT_0);

    }
 ).withName("Go to" + target.in(Rotations));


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
        ()-> {

            Angle Yaw_ = turretFilter(rawYaw.get());
            Angle Pitch_ = rawPitch.get();

           Yaw.runUnprofiledPosition(Yaw_, PIDSlot.SLOT_0);
            Pitch.runUnprofiledPosition(Pitch_, PIDSlot.SLOT_0);

        }



    );

}
}
