package frc.robot.subsystems.arm;

public interface ArmIO {
    // three input 0, 45, 90
    public void periodic();
    public void goToPosition(double goal);
    
}