// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.Swerve;

/**
 * Drives the robot to a desired range from the alliance hub while aiming at it.
 * The driver retains lateral (strafe) control, which produces an arcing motion.
 * 
 * <p>Uses odometry-based pose estimation for both range-keeping and aiming,
 * rather than raw Limelight pixel data, so it works even when tags are
 * momentarily occluded.</p>
 */
public class DriveWithRangeImproved extends Command {

  private final Swerve drivetrain;
  private final DoubleSupplier lateralSpeed;
  private final double desiredRange;

  // Closed-loop PID for maintaining the desired distance from the hub
  private final PIDController rangePID = new PIDController(1.5, 0.0, 0.1);

  /**
   * Creates a new DriveWithRangeImproved.
   *
   * @param lateralInput joystick axis for lateral (strafe) movement
   * @param swerve       the drivetrain subsystem
   * @param range        the desired distance to the hub, in meters
   */
  public DriveWithRangeImproved(DoubleSupplier lateralInput, Swerve swerve, double range) {
    drivetrain = swerve;
    lateralSpeed = lateralInput;
    desiredRange = range;

    // Prevent oscillation around the setpoint
    rangePID.setTolerance(0.05); // 5 cm

    addRequirements(swerve);
  }

  @Override
  public void initialize() {
    rangePID.reset();
    // Filter to only scoring-relevant tags while this command is active
    drivetrain.getAimingCamera().setValidIDs(VisionConstants.targetingIDs);
  }

  @Override
  public void execute() {
    Pose2d robotPose = drivetrain.getPose2d();
    Pose2d hub = drivetrain.getTargetHub();

    // --- Range control (forward/backward towards or away from hub) ---
    double currentRange = drivetrain.getDistanceFromHub();
    // PID output: positive = too far away, drive closer; negative = too close, back up
    double rangeOutput = rangePID.calculate(currentRange, desiredRange);
    // Clamp so we never command more than slow-mode max speed
    rangeOutput = MathUtil.clamp(rangeOutput,
        -SwerveConstants.maxDriveSpeed * SwerveConstants.slowModeVal,
         SwerveConstants.maxDriveSpeed * SwerveConstants.slowModeVal);

    // Convert the scalar range speed into a field-relative vector pointing toward the hub
    Translation2d robotToHub = hub.getTranslation().minus(robotPose.getTranslation());
    // Unit vector from robot → hub
    Translation2d direction = robotToHub.div(robotToHub.getNorm());
    // Scale by PID output to get the forward/backward velocity vector
    Translation2d rangeVelocity = direction.times(rangeOutput);

    // --- Lateral control (driver strafe, perpendicular to the hub line) ---
    // Rotate the direction vector 90° to get the perpendicular axis
    Translation2d lateral = new Translation2d(-direction.getY(), direction.getX());
    double driverLateral = lateralSpeed.getAsDouble() * SwerveConstants.maxDriveSpeed * SwerveConstants.slowModeVal;
    Translation2d lateralVelocity = lateral.times(driverLateral);

    // --- Combine into a single field-relative translation ---
    Translation2d combinedTranslation = rangeVelocity.plus(lateralVelocity);

    // --- Rotation: aim at the hub using the Swerve subsystem's existing PID ---
    double rotationSpeed = drivetrain.getPointAtPoseSpeed();

    drivetrain.drive(combinedTranslation, rotationSpeed, true, false);
  }

  @Override
  public void end(boolean interrupted) {
    // Restore full tag set so normal driving/vision works
    drivetrain.getAimingCamera().setValidIDs(VisionConstants.allIDs);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
