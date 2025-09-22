// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;
import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.xrp.XRPRangefinder;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.AutonomousDistance;
import frc.robot.commands.AutonomousTime;
import frc.robot.commands.CustomCommands;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
@Logged
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final Drivetrain m_drivetrain = new Drivetrain();
  // private final XRPOnBoardIO m_onboardIO = new XRPOnBoardIO();
  private final Arm m_arm = new Arm();
  LinearFilter filter = LinearFilter.singlePoleIIR(0.1, 0.02);
  private Distance rangefinderdistance = Meters.zero();

  // Assumes a gamepad plugged into channel 0
  private final CommandXboxController m_controller = new CommandXboxController(0);
  private final XRPRangefinder rangefinder = new XRPRangefinder();

  // Create SmartDashboard chooser for autonomous routines
  private final SendableChooser<Command> m_chooser = new SendableChooser<>();

  private final Trigger rangeLessThanHalfFoot = new Trigger(() -> getRangeDistance().lt(Feet.of(0.5)));

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command is arcade drive. This will run unless another command
    // is scheduled over it.
    m_drivetrain.setDefaultCommand(m_drivetrain.arcadeDriveCommand(() -> -m_controller.getLeftY(), () -> -m_controller.getLeftX()));

    // Example of how to use the onboard IO
    // Trigger userButton = new Trigger(m_onboardIO::getUserButtonPressed);
    // userButton
    //     .onTrue(new PrintCommand("USER Button Pressed"))
    //     .onFalse(new PrintCommand("USER Button Released"));
    rangeLessThanHalfFoot.whileTrue(Commands.repeatingSequence(m_arm.setAngleCommand(0), Commands.waitSeconds(0.5), m_arm.setAngleCommand(90), Commands.waitSeconds(0.5)));
    m_controller.a()
        .onTrue(new InstantCommand(() -> m_arm.setAngle(90.0), m_arm))
        .onFalse(new InstantCommand(() -> m_arm.setAngle(0.0), m_arm));

    m_controller.b()
        .onTrue(CustomCommands.evasive(m_drivetrain, m_arm));

    m_controller.y()
        .onTrue(CustomCommands.parry(m_drivetrain, m_arm));
    
    m_controller.x()
        .onTrue(CustomCommands.attack(m_drivetrain, m_arm));

   m_controller.rightBumper()
       .whileTrue(new RunCommand(() -> m_arm.setAngle(m_controller.getRightX() * 180), m_arm));
    
    m_controller.leftStick()
        .onTrue(CustomCommands.hogRider(m_drivetrain, m_arm, () -> rangefinder.getDistanceInches()));
    
    m_controller.leftBumper()
      .onTrue(CustomCommands.footballCharge(m_drivetrain, m_arm));
  
    // Setup SmartDashboard options
    m_chooser.setDefaultOption("Auto Routine Distance", new AutonomousDistance(m_drivetrain));
    m_chooser.addOption("Auto Routine Time", new AutonomousTime(m_drivetrain));
    SmartDashboard.putData(m_chooser);
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() { 
    return m_chooser.getSelected();
  }

  public void updaterange() {
    double distance = filter.calculate(rangefinder.getDistanceMeters());
    rangefinderdistance = Meters.of(distance);
  }

  @Logged
  public Distance getRangeDistance() {
    return rangefinderdistance;
  }
  /**
   * Use this to pass the teleop command to the main {@link Robot} class.
   *
   * @return the command to run in teleop
   */
  }
