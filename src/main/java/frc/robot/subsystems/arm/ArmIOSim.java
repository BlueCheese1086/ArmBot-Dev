package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class ArmIOSim implements ArmIO {

  private ArmFeedforward ff =
      new ArmFeedforward(kS.getAsDouble(), kG.getAsDouble(), kV.getAsDouble());
  private ProfiledPIDController pid =
      new ProfiledPIDController(kP.getAsDouble(), 0, kD.getAsDouble(), new Constraints(3.8, 4.8));
  private DCMotorSim arm;
  private double volts = 0.0;

  public ArmIOSim() {
    this.arm = new DCMotorSim(LinearSystemId.createDCMotorSystem(armMotor, MOI, gearing), armMotor);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    arm.update(0.02);
    inputs.armRadians = arm.getAngularPositionRad();
    inputs.velocityRPS = arm.getAngularVelocityRadPerSec();
    inputs.current = arm.getCurrentDrawAmps();
    inputs.temprature = 20;
    inputs.isConnected = true;
    inputs.volts = volts;
    inputs.armSetpoint = pid.getGoal().position;

    if (kP.hasChanged(hashCode())) {
      pid.setP(kP.getAsDouble());
    }

    if (kI.hasChanged(hashCode())) {
      pid.setI(kI.getAsDouble());
    }

    if (kD.hasChanged(hashCode())) {
      pid.setD(kD.getAsDouble());
    }

    if (kV.hasChanged(hashCode())) {
      ff.setKv(kV.getAsDouble());
    }

    if (kS.hasChanged(hashCode())) {
      ff.setKs(kS.getAsDouble());
    }

    if (kA.hasChanged(hashCode())) {
      ff.setKa(kA.getAsDouble());
    }

    if (kG.hasChanged(hashCode())) {
      ff.setKg(kG.getAsDouble());
    }
  }

  @Override
  public void setVoltage(double volts) {
    this.volts = volts;
    arm.setInputVoltage(MathUtil.clamp(volts, -12, 12));
  }

  @Override
  public void setArmRadians(double radians) {
    pid.setGoal(radians);
    setVoltage(pid.calculate(arm.getAngularPositionRad()) + ff.calculate(radians, 0.0));
  }

  @Override
  public void resetEncoder() {
    arm.setState(0.0, 0.0);
    pid.setGoal(0.0);
  }
}
