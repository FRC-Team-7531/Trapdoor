// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Localization.localization;

public class vision extends SubsystemBase {

  private final localization localization;
  private Field2d field = new Field2d();
  /** Creates a new vision. */
  public vision(CommandSwerveDrivetrain drivetrain) {
    localization = new localization(drivetrain);
    SmartDashboard.putData("Field", field);
  }
  

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    localization.updateOdometry("limelight-barbuda");
    field.setRobotPose(localization.getRobotPose());
  }
}
