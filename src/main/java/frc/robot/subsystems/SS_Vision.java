// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SendableBuilderImpl;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Telemetry;
import frc.robot.Localization.LimelightHelpers;
import frc.robot.Localization.localization;

public class SS_Vision extends SubsystemBase {
  /** Creates a new SS_Vision. */

  NetworkTable limelightTableBarbuda = NetworkTableInstance.getDefault().getTable("limelight-barbuda");

  double[] poseEstimateAntigua;
  double[] poseEstimateBarbuda;

  SendableBuilderImpl builder = new SendableBuilderImpl();
  public SS_Vision() {
    LimelightHelpers.getTV("");

    poseEstimateBarbuda = limelightTableBarbuda.getEntry("botpose_orb_wpiblue").getDoubleArray(new double[6]);

    builder.setTable(NetworkTableInstance.getDefault().getTable("MyField"));
    localization.getField2d().initSendable(builder);
    builder.startListeners();
  }

  public void setVariables() {
    limelightTableBarbuda = NetworkTableInstance.getDefault().getTable("limelight-barbuda");

    if (limelightTableBarbuda != null) {
      poseEstimateBarbuda = limelightTableBarbuda.getEntry("botpose_orb_wpiblue").getDoubleArray(poseEstimateBarbuda);
    }
  }

  public double[] getPoseEstimateBarbuda() {
    return poseEstimateBarbuda;
  }

  localization localization = new localization();

  @Override
  public void periodic() {
    localization.updateOdometry("limelight-barbuda");
  }
}
