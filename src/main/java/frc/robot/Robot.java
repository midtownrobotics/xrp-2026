// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;
import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.epilogue.Epilogue;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.xrp.XRPRangefinder;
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
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
@Logged
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;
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

  private final Trigger rangeLessThanHalfFoot =
      new Trigger(
          () -> {
            Distance distance = getRangeDistance();
            return distance.gt(Meters.zero()) && distance.lt(Feet.of(0.5));
          });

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
        .whileTrue(
            new RunCommand(
                () -> m_arm.setAngle((m_controller.getRightX() + 1.0) * 90.0), m_arm));
    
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
  double rawDistance = rangefinder.getDistanceMeters();
  if (Double.isFinite(rawDistance) && rawDistance > 0.0) {
    rangefinderdistance = Meters.of(filter.calculate(rawDistance));
  } else {
    rangefinderdistance = Meters.zero();
  }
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

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    // Instantiate our RobotContainer.  This will perform all our button bindings, and put our
    // autonomous chooser on the dashboard.
    if (RobotBase.isSimulation()) {
      // Button bindings are polled before simulationInit(), so suppress expected missing-controller
      // warnings here. FMS connections always override this setting and retain the warning.
      DriverStation.silenceJoystickConnectionWarning(true);
    }
    DataLogManager.start(); // Optional to mirror the NetworkTables-logged data to a file on disk
    Epilogue.bind(this);
    configureButtonBindings();
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    updaterange();
    CommandScheduler.getInstance().run();
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {}

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {}
}
