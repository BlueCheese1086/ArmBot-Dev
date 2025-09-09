package frc.robot.subsystems.arm;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.util.LoggedTunableNumber;

public class ArmConstants {
  public static final DCMotor armMotor = DCMotor.getKrakenX60(1);
  public static final double MOI = 0.001; // test idk
  public static final double gearing = 5 / 1; // again idk

  public static LoggedTunableNumber kP = new LoggedTunableNumber("Arm/PID/kP", 2.0);
  public static LoggedTunableNumber kI = new LoggedTunableNumber("Arm/PID/kI", 0.0);
  public static LoggedTunableNumber kD = new LoggedTunableNumber("Arm/PID/kD", 0.0);

  public static LoggedTunableNumber kS = new LoggedTunableNumber("Arm/FF/kS", 0.0);
  public static LoggedTunableNumber kG = new LoggedTunableNumber("Arm/FF/kG", 0.0);
  public static LoggedTunableNumber kV = new LoggedTunableNumber("Arm/FF/kV", 3.8);
  public static LoggedTunableNumber kA = new LoggedTunableNumber("Arm/FF/kA", 4.0);
}
