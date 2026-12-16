// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Localization.LimelightHelpers;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;


/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class traindriver extends Command {
  CommandSwerveDrivetrain drivetrain;
  /** Creates a new traindriver. */
  public traindriver(CommandSwerveDrivetrain SS_drivetrain) {
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(SS_drivetrain);
    this.drivetrain = SS_drivetrain;
  }

    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity
    public final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    PIDController rController = new PIDController(5  , 0, 0);

  // Called when the command is initially scheduled. var
  @Override
  public void initialize() {
    rController.setSetpoint(0);
    rController.setTolerance(3);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    drivetrain.applyRequest(() -> 
                 drive.withVelocityX(0) // Drive forward with negative Y (forward)
                   .withVelocityY(0) // Drive left with negative X (left)
                    .withRotationalRate(rController.calculate(LimelightHelpers.getTX("limelight-barbuda"))) // Drive counterclockwise with negative X (left) 
            );
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
