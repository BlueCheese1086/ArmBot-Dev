package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
  @AutoLog
  public class ArmIOInputs {
    public double armRadians = 0.0;
    public double velocityRPS = 0.0;
    public double temprature = 0.0;
    public double current = 0.0;
    public double volts = 0.0;
    public double armSetpoint = 0.0;
    public boolean isConnected = false;
  }

  public default void resetEncoder(double position) {}

  public default void resetEncoder() {}

  public default void setVoltage(double volts) {}

  public default void setArmRadians(double radians) {}

  public default void updateInputs(ArmIOInputs inputs) {}
}
