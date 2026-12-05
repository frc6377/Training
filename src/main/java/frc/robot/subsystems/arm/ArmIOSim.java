package frc.robot.subsystems.arm;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

public class ArmIOSim implements ArmIO {
    private final SingleJointedArmSim m_SingleJointedArmSim = new SingleJointedArmSim(
            ArmConstants.hi,
            ArmConstants.ArmGearBox,
            ArmConstants.ArmGearing,
            ArmConstants.jKgMetersSquared,
            ArmConstants.MinArmAngle,
            ArmConstants.MaxArmAngle,
            true,
            0,
            0.0);

    PIDController pid = new PIDController(ArmConstants.P, ArmConstants.I, ArmConstants.D);

    public void goToPosition(double goal) {
        pid.setSetpoint(goal);

        // With the setpoint value we run PID control like normal
        double pidOutput = pid.calculate(m_SingleJointedArmSim.getAngleRads());
        // double feedforwardOutput =
        // m_feedforward.calculate(pid.getSetpoint().velocity);
        m_SingleJointedArmSim.setInputVoltage(pidOutput);
    }

    public void periodic() {
    m_SingleJointedArmSim.update(0.020);
    }

}
