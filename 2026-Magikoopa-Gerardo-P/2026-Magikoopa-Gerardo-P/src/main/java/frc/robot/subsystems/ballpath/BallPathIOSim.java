package frc.robot.subsystems.ballpath;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class BallPathIOSim implements BallPathIO {
  private final DCMotorSim m_ballPathMotorSim;
  private final DCMotor m_ballPathMotorGearbox = DCMotor.getKrakenX60(1);

  private Voltage m_appliedVolts = Volts.of(0.0);

  public BallPathIOSim() {
    m_ballPathMotorSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(m_ballPathMotorGearbox, 0.0001, 1.0),
            m_ballPathMotorGearbox);
  }

  @Override
  public void updateInputs(BallPathIOInputs inputs) {
    m_ballPathMotorSim.setInputVoltage(m_appliedVolts.in(Volts));
    m_ballPathMotorSim.update(0.02);

    // sim inputs
    inputs.connected = true;
    inputs.positionRad = m_ballPathMotorSim.getAngularPositionRad();
    inputs.velocityRadPerSec = m_ballPathMotorSim.getAngularVelocityRadPerSec();
    inputs.appliedVolts = m_appliedVolts.in(Volts);
    inputs.currentAmps = m_ballPathMotorSim.getCurrentDrawAmps();
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_appliedVolts = voltage;
  }
}
