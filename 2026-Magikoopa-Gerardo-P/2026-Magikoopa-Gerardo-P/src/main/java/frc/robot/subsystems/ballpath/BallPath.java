package frc.robot.subsystems.ballpath;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class BallPath extends SubsystemBase {
  private final BallPathIO io;
  private final BallPathIOInputsAutoLogged inputs = new BallPathIOInputsAutoLogged();
  private final Alert motorDisconnectedAlert =
      new Alert("Ball Path Motor Disconnected", AlertType.kError);

  Voltage m_ballPathVoltage = Volts.of(0.0);

  public BallPath(BallPathIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.setVoltage(m_ballPathVoltage);
    io.updateInputs(inputs);
    Logger.processInputs("BallPath", inputs);
    motorDisconnectedAlert.set(!inputs.connected);
  }

  public double getVelocity() {
    return inputs.velocityRadPerSec;
  }

  public Command ballPathRun() {
    return Commands.runOnce(
        () -> {
          m_ballPathVoltage = Volts.of(0.8 * 12.0);
        });
  }

  public Command ballPathStop() {
    return Commands.runOnce(
        () -> {
          m_ballPathVoltage = Volts.of(0.0);
        });
  }
}
