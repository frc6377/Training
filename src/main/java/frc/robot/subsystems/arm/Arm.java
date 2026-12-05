package frc.robot.subsystems.arm;

import com.ctre.phoenix6.configs.TalonFXConfiguration;

import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;



public class Arm extends SubsystemBase {
    //when spesific button is pressed ie x,y,z are pressed set arm to 0, 45, or 90 degrees
    // when x is pressed set position to 0 degrees
        
    //I forgor every thing
    ArmIO armIO;
    /*
     * Simulation classes help us simulate what's going on, including gravity.
     * 
     */
    public Arm(ArmIO pizza) {
        armIO = pizza;
    }
}
