package frc.robot.subsystems.ballpath;

import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

public interface BallPathIO {
  @AutoLog
  public static class BallPathIOInputs {
    boolean connected = false;
    double positionRad = 0.0;
    double velocityRadPerSec = 0.0;
    double appliedVolts = 0.0;
    double currentAmps = 0.0;
  }

  default void updateInputs(BallPathIOInputs inputs) {}

  default void setVoltage(Voltage voltage) {}
}
