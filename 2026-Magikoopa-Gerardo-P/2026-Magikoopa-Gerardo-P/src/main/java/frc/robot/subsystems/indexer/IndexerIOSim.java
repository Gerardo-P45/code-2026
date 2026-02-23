package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class IndexerIOSim implements IndexerIO {
  private final DCMotorSim m_indexerMotorSim;
  private final DCMotor m_indexerMotorGearbox = DCMotor.getKrakenX60(1);
  private Voltage m_appliedVolts = Volts.of(0.0);

  public IndexerIOSim() {
    m_indexerMotorSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(m_indexerMotorGearbox, 0.0001, 1.0),
            m_indexerMotorGearbox);
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    m_indexerMotorSim.setInputVoltage(m_appliedVolts.in(Volts));
    m_indexerMotorSim.update(0.02);

    // Update inputs
    inputs.connected = true;
    inputs.positionRad = m_indexerMotorSim.getAngularPositionRad();
    inputs.velocityRadPerSec = m_indexerMotorSim.getAngularVelocityRadPerSec();
    inputs.appliedVolts = m_appliedVolts.in(Volts);
    inputs.currentAmps = m_indexerMotorSim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_appliedVolts = voltage;
  }
}
