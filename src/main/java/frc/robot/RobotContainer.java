package frc.robot;

import frc.robot.subsystems.SwerveDriveSubsystem;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class RobotContainer {
    private final SwerveDriveSubsystem m_swerveDrive = new SwerveDriveSubsystem();

    public RobotContainer() {
        // Configure the default command for the swerve drive
        final CommandXboxController m_driverController = new CommandXboxController(0); // Assuming controller is on port 0
        m_swerveDrive.setDefaultCommand(
            new RunCommand(
                () -> m_swerveDrive.drive(m_driverController.getLeftX(), m_driverController.getLeftY(),  -m_driverController.getRawAxis(2)), // spin in place using right stick X

                m_swerveDrive
            )
        );
        RobotConfig config;
            try{
            config = RobotConfig.fromGUISettings();
            } catch (Exception e) {
            // Handle exception as needed
            e.printStackTrace();
            }
        AutoBuilder.configure(
            this::getPose, // Robot pose supplier
            this::resetPose, // Method to reset odometry (will be called if your auto has a starting pose)
            () -> m_swerveDrive.(), // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE

// WRITE A FUNCTION TO TURN ABSOLUTE LOCATION AND CURRENT SPEED INTO RELATIVE VELOCITY, 20 ms gap between tracked positions and compare to current position, raise the level of Chassis speeds chassis field relative to the public class level, then directly steal it to input

            (speeds, feedforwards) -> m_swerveDrive.drive(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond), // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also optionally outputs individual module feedforwards
            new PPHolonomicDriveController( // PPHolonomicController is the built in path following controller for holonomic drive trains
                    new PIDConstants(5.0, 0.0, 0.0), // Translation PID constants
                    new PIDConstants(5.0, 0.0, 0.0) // Rotation PID constants
            ),
            config, // The robot configuration
            () -> {
              // Boolean supplier that controls when the path will be mirrored for the red alliance
              // This will flip the path being followed to the red side of the field.
              // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

              var alliance = DriverStation.getAlliance();
              if (alliance.isPresent()) {
                return alliance.get() == DriverStation.Alliance.Red;
              }
              return false;
            },
            this // Reference to this subsystem to set requirements
    );

        // Configure button bindings
        configureBindings();
    }

    private void configureBindings() {
        // Add button bindings here (e.g., joystick buttons)
        
    }

    public Command getAutonomousCommand() {
        // Return the autonomous command
        return null; // Replace with an actual autonomous command if needed
    }
}

