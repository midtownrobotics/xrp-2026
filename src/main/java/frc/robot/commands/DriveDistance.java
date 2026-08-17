// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.Drivetrain;
import edu.wpi.first.wpilibj2.command.Command;

public class DriveDistance extends Command {
  private static final double kMinimumProgressInches = 0.05;
  private static final double kStallTimeoutSeconds = 2.0;

  private final Drivetrain m_drive;
  private final DoubleSupplier m_distanceSupplier;
  private double m_distance;
  private final double m_speed;
  private final Timer m_stallTimer = new Timer();
  private double m_lastProgress;

  /**
   * Creates a new DriveDistance. This command will drive your your robot for a desired distance at
   * a desired speed.
   *
   * @param speed The speed at which the robot will drive
   * @param inches The number of inches the robot will drive
   * @param drive The drivetrain subsystem on which this command will run
   */
  public DriveDistance(double speed, double inches, Drivetrain drive) {
    this(speed, () -> inches, drive);
  }

  /**
   * Creates a drive command that samples its target distance when the command starts.
   *
   * @param speed The speed at which the robot will drive
   * @param inches Supplies the target distance in inches
   * @param drive The drivetrain subsystem on which this command will run
   */
  public DriveDistance(double speed, DoubleSupplier inches, Drivetrain drive) {
    m_distanceSupplier = inches;
    m_speed = speed;
    m_drive = drive;
    addRequirements(drive);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    double requestedDistance = m_distanceSupplier.getAsDouble();
    m_distance = Double.isFinite(requestedDistance) ? Math.abs(requestedDistance) : 0.0;
    m_drive.arcadeDrive(0, 0);
    m_drive.resetEncoders();
    m_lastProgress = 0.0;
    m_stallTimer.restart();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (m_distance > 0.0) {
      m_drive.arcadeDrive(m_speed, 0);
    }
    double progress = Math.abs(m_drive.getAverageDistanceInch());
    if (progress >= m_lastProgress + kMinimumProgressInches) {
      m_lastProgress = progress;
      m_stallTimer.restart();
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_stallTimer.stop();
    m_drive.arcadeDrive(0, 0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    // Compare distance travelled from start to desired distance
    return Math.abs(m_drive.getAverageDistanceInch()) >= m_distance
        || m_stallTimer.hasElapsed(kStallTimeoutSeconds);
  }
}
