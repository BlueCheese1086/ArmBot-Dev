package frc.robot.subsystems.arm;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {
  public ArmIO io;
  public ArmIOInputsAutoLogged inputs;
  private Mechanism2d mech = new Mechanism2d(3, 3);
  private MechanismRoot2d root = mech.getRoot("Arm", 2, 0);
  private MechanismLigament2d elevator;
  private MechanismLigament2d arm;

  public Arm(ArmIO io) {
    this.io = io;
    inputs = new ArmIOInputsAutoLogged();
    elevator = root.append(new MechanismLigament2d("elevator", 2, 90));
    arm = elevator.append(new MechanismLigament2d("arm", 0.5, 0, 6, new Color8Bit(Color.kRed)));
  }

  public void setVoltage(double volts) {
    io.setVoltage(volts);
  }

  public void setArmRadians(double radians) {
    arm.setAngle(Rotation2d.fromRadians(radians));
    io.setArmRadians(radians);
  }

  public void resetEncoder() {
    io.resetEncoder();
  }

  public Command setArmPosition(double radians) {
    return Commands.run(
            () -> {
              setArmRadians(radians);
            },
            this)
        .until(() -> Math.abs(inputs.armSetpoint) - Math.abs(inputs.armRadians) <= 0.1);
  }

  @Override
  public void periodic() {
    Logger.processInputs("Arm", inputs);
    io.updateInputs(inputs);
    SmartDashboard.putData("Mech", mech);
  }
}
