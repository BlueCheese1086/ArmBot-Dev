// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.elevator.ElevatorConstants.*;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

public class ElevatorIOSparkMax implements ElevatorIO {
  private SparkMaxConfig config = new SparkMaxConfig();

  private SparkMax leftSparky = new SparkMax(11, MotorType.kBrushless);
  private SparkMax rightSparky = new SparkMax(12, MotorType.kBrushless);

  public RelativeEncoder encoder;

  public ElevatorIOSparkMax() {
    config.idleMode(IdleMode.kCoast).inverted(false).voltageCompensation(12);

    config
        .encoder
        .positionConversionFactor(ElevatorConstants.positionConversionFactor)
        .velocityConversionFactor(ElevatorConstants.positionConversionFactor / 60);

    config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);

    leftSparky.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    config.follow(leftSparky, true);

    rightSparky.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    encoder = leftSparky.getEncoder();
    encoder.setPosition(0.0);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    inputs.position = Meters.of(encoder.getPosition());

    inputs.leftCurrent = Amps.of(leftSparky.getOutputCurrent());
    inputs.rightCurrent = Amps.of(rightSparky.getOutputCurrent());

    inputs.leftVolts = Volts.of(leftSparky.getAppliedOutput() * leftSparky.getBusVoltage());
    inputs.rightVolts = Volts.of(rightSparky.getAppliedOutput() * rightSparky.getBusVoltage());

    inputs.velocity = MetersPerSecond.of(encoder.getVelocity());

    if (kP.hasChanged(hashCode())) {
      resetPIDValues();
    }

    if (kI.hasChanged(hashCode())) {
      resetPIDValues();
    }

    if (kD.hasChanged(hashCode())) {
      resetPIDValues();
    }

    if (kV.hasChanged(hashCode())) {
      resetFFValues();
    }

    if (kS.hasChanged(hashCode())) {
      resetFFValues();
    }

    if (kA.hasChanged(hashCode())) {
      resetFFValues();
    }

    if (kG.hasChanged(hashCode())) {
      resetFFValues();
    }
  }

  private void resetPIDValues() {
    config.closedLoop.pid(kP.getAsDouble(), kI.getAsDouble(), kD.getAsDouble());
    leftSparky.configure(
        config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  private void resetFFValues() {
    config.closedLoop.velocityFF(kV.getAsDouble());
    leftSparky.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void setVolts(double volts) {
    leftSparky.setVoltage(volts);
  }

  @Override
  public void resetEncoder() {
    encoder.setPosition(0.0);
  }
}
