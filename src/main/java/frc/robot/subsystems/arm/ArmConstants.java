package frc.robot.subsystems.arm;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.system.plant.DCMotor;

public final class ArmConstants {
    public static double ArmGearing = 100;
    public static double ArmMass = 4;
    public static double MinArmAngle = -20;
    public static double MaxArmAngle = 100;
    public static double ArmLength = .6;
    public static double ArmGearBox = 8;
    public static DCMotor hi = DCMotor.getFalcon500(1);
    public static double jKgMetersSquared = 2; 

    public static double P = 0.01;
    public static double I = 0;
    public static double D = 0;
    
}
