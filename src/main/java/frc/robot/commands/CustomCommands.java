package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;



//import frc.robot.commands.AutonomousDistance;

public class CustomCommands {
    public static Command evasive(Drivetrain drivetrain, Arm m_arm)
    {
      return Commands.sequence(
            new DriveDistance(-1, 24, drivetrain),
            new InstantCommand(() -> m_arm.setAngle(0), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(15), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(0), m_arm)
        );
    }

    public static Command parry(Drivetrain drivetrain, Arm m_arm)
    {
        return Commands.sequence(
            new InstantCommand(() -> m_arm.setAngle(90), m_arm),
            new DriveDistance(-1, 2, drivetrain),
            new InstantCommand(() -> m_arm.setAngle(0), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(90), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(0), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(90), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(0), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(90), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(0), m_arm),
            new WaitCommand(0.2),
            new DriveDistance(1,2 , drivetrain)
        );
    }

    public static Command attack(Drivetrain drivetrain, Arm m_arm)
    {
        return Commands.sequence(
            new DriveDistance(1, 2, drivetrain),
            new InstantCommand(() -> m_arm.setAngle(90), m_arm),
            new WaitCommand(0.2),
            new InstantCommand(() -> m_arm.setAngle(-50), m_arm)
        );
    }

   public static Command hogRider(Drivetrain drivetrain, Arm m_arm, DoubleSupplier rangefinder)
    {
        return Commands.sequence(
            new InstantCommand(() -> System.out.println("hogRider running, distance = " + rangefinder.getAsDouble())),
            new DriveDistance(1, rangefinder.getAsDouble(), drivetrain),
            new InstantCommand(() -> m_arm.setAngle(90), m_arm),
            new InstantCommand(() -> m_arm.setAngle(0), m_arm),
            new WaitCommand(0.2)
        );
   }

   public static Command footballCharge(Drivetrain drivetrain, Arm m_arm)
   {
    return Commands.sequence(
        new InstantCommand(() -> m_arm.setAngle(90), m_arm),
        new DriveDistance(1, 120, drivetrain)
    );
   }

   public static Command backAndForth(Drivetrain drivetrain)
   {
        return Commands.sequence(
            new DriveTime(1, 0.5, drivetrain),
            new WaitCommand(0.52),
            new DriveTime(-1, 0.5, drivetrain),
            new WaitCommand(0.52),
            new DriveTime(1, 0.5, drivetrain),
            new WaitCommand(0.52),
            new DriveTime(-1, 0.5, drivetrain),
            new WaitCommand(0.52)
        );
   }

   public static Command whirlwind(Drivetrain drivetrain)
   {
        return Commands.sequence(
            new TurnTime(1, 5, drivetrain)
        );
   }
}
