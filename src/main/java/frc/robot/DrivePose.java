// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim;
import edu.wpi.first.wpilibj.simulation.EncoderSim;

/** Estimates and publishes the robot pose from two quadrature encoders. */
final class DrivePose {
  // Dimensions and encoder resolution of the virtual classroom robot.
  private static final double WHEEL_DIAMETER_METERS = 0.1524;
  private static final double PULSES_PER_WHEEL_REVOLUTION = 256.0;
  private static final double TRACK_WIDTH_METERS = 0.60; // Left to right wheel center spacing.
  private static final double METERS_PER_PULSE =
      Math.PI * WHEEL_DIAMETER_METERS / PULSES_PER_WHEEL_REVOLUTION;
  private static final Pose2d STARTING_POSE = new Pose2d(2.0, 2.0, new Rotation2d());

  private static final double GEAR_REDUCTION = 10.71;
  private static final double MASS_KG = 45.0;
  private static final double MOMENT_OF_INERTIA_KG_METERS_SQUARED = 5.0;

  private final Encoder leftEncoder = new Encoder(0, 1);
  private final Encoder rightEncoder = new Encoder(2, 3);
  private final DifferentialDriveKinematics kinematics =
      new DifferentialDriveKinematics(TRACK_WIDTH_METERS);
  private final DifferentialDrivetrainSim drivetrainSim = new DifferentialDrivetrainSim(
      DCMotor.getCIM(1), GEAR_REDUCTION, MOMENT_OF_INERTIA_KG_METERS_SQUARED,
      MASS_KG, WHEEL_DIAMETER_METERS / 2.0, TRACK_WIDTH_METERS, null);
  private final EncoderSim leftEncoderSim = new EncoderSim(leftEncoder);
  private final EncoderSim rightEncoderSim = new EncoderSim(rightEncoder);

  private final StructPublisher<Pose2d> posePublisher;
  private final DoublePublisher leftDistancePublisher;
  private final DoublePublisher rightDistancePublisher;

  private Pose2d pose = STARTING_POSE;
  private double previousLeftMeters;
  private double previousRightMeters;

  DrivePose() {
    drivetrainSim.setPose(STARTING_POSE);
    leftEncoder.setDistancePerPulse(METERS_PER_PULSE);
    rightEncoder.setDistancePerPulse(METERS_PER_PULSE);
    previousLeftMeters = leftEncoder.getDistance();
    previousRightMeters = rightEncoder.getDistance();

    NetworkTable table = NetworkTableInstance.getDefault().getTable("Drive");
    posePublisher = table.getStructTopic("Pose", Pose2d.struct).publish();
    leftDistancePublisher = table.getDoubleTopic("LeftDistanceMeters").publish();
    rightDistancePublisher = table.getDoubleTopic("RightDistanceMeters").publish();
  }

  void update() {
    double leftMeters = leftEncoder.getDistance();
    double rightMeters = rightEncoder.getDistance();
    // The average wheel travel moves the robot forward. The difference turns it.
    pose = pose.exp(kinematics.toTwist2d(
        leftMeters - previousLeftMeters, rightMeters - previousRightMeters));
    previousLeftMeters = leftMeters;
    previousRightMeters = rightMeters;

    posePublisher.set(pose);
    leftDistancePublisher.set(leftMeters);
    rightDistancePublisher.set(rightMeters);
  }

  void updateSimulation(double leftVolts, double rightVolts, double periodSeconds) {
    drivetrainSim.setInputs(leftVolts, rightVolts);
    drivetrainSim.update(periodSeconds);

    leftEncoderSim.setDistance(drivetrainSim.getLeftPositionMeters());
    rightEncoderSim.setDistance(drivetrainSim.getRightPositionMeters());
    leftEncoderSim.setRate(drivetrainSim.getLeftVelocityMetersPerSecond());
    rightEncoderSim.setRate(drivetrainSim.getRightVelocityMetersPerSecond());
  }
}
