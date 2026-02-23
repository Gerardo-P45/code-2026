package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Indexer extends SubsystemBase {
  private final IndexerIO io;
  private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
  private final Alert motorDisconnectedAlert =
      new Alert("Indexer Motor Disconncted", AlertType.kError);

  Voltage indexerVoltage = Volts.of(0.0);

  public Indexer(IndexerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.setVoltage(indexerVoltage);
    io.updateInputs(inputs);
    Logger.processInputs("Indexer", inputs);
    motorDisconnectedAlert.set(!inputs.connected);
  }

  public Command indexerRun() {
    return runOnce(
        () -> {
          indexerVoltage = Volts.of(12.0);
        });
  }

  public Command indexerStop() {
    return runOnce(
        () -> {
          indexerVoltage = Volts.of(0.0);
        });
  }

  // todo rename this method
  public Command indexerRunBackwards() {
    return runOnce(
        () -> {
          indexerVoltage = Volts.of(12.0).times(-1);
        });
  }
}
