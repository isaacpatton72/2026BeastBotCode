// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.Swerve;

/**
 * Continuously aims the robot at the alliance hub while the driver retains
 * full translational control. Uses the odometry-based point-at-pose PID
 * already configured in the Swerve subsystem, so it keeps tracking even
 * when AprilTags are temporarily out of view.
 */
public class DriveWithAimImproved extends Command {

  private final Swerve drivetrain;
  private final DoubleSupplier forwardSpeed;
  private final DoubleSupplier strafeSpeed;

  /**
   * Creates a new DriveWithAimImproved.
   *
   * @param forward joystick axis for forward/backward movement
   * @param strafe  joystick axis for left/right movement
   * @param swerve  the drivetrain subsystem
   */
  public DriveWithAimImproved(DoubleSupplier forward, DoubleSupplier strafe, Swerve swerve) {
    drivetrain = swerve;
    forwardSpeed = forward;
    strafeSpeed = strafe;
    addRequirements(swerve);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    // Driver controls translation freely
    Translation2d translation = new Translation2d(
        forwardSpeed.getAsDouble() * SwerveConstants.maxDriveSpeed * SwerveConstants.slowModeVal,
        strafeSpeed.getAsDouble() * SwerveConstants.maxDriveSpeed * SwerveConstants.slowModeVal);

    // Rotation is fully automated — aim at the alliance hub
    double rotationSpeed = drivetrain.getPointAtPoseSpeed();

    drivetrain.drive(translation, rotationSpeed, true, false);
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {
    return false;
  }
}
