package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants;

public class IndexerIOTalonFX implements IndexerIO {
  private final CANBus kCanBus = new CANBus();
  private final TalonFX m_indexerMotor = new TalonFX(Constants.kIndexerMotorID, kCanBus);
  Debouncer m_indexerDebounce = new Debouncer(0.5);

  /* Status signals */
  private final StatusSignal<Angle> m_indexerPosition;
  private final StatusSignal<AngularVelocity> m_indexerVelocity;
  private final StatusSignal<Voltage> m_indexerAppliedVolts;
  private final StatusSignal<Current> m_indexerCurrent;

  /* Voltage output */
  VoltageOut m_voltageOut = new VoltageOut(0);

  public IndexerIOTalonFX() {
    TalonFXConfigurator indexerConfigurator = m_indexerMotor.getConfigurator();
    tryUntilOk(5, () -> indexerConfigurator.apply(Constants.indexerConfig));

    m_indexerPosition = m_indexerMotor.getPosition();
    m_indexerVelocity = m_indexerMotor.getVelocity();
    m_indexerAppliedVolts = m_indexerMotor.getMotorVoltage();
    m_indexerCurrent = m_indexerMotor.getStatorCurrent();

    m_indexerMotor.setPosition(0);
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        m_indexerPosition, m_indexerVelocity, m_indexerAppliedVolts, m_indexerCurrent);
    inputs.connected = m_indexerDebounce.calculate(m_indexerMotor.isConnected());
    inputs.positionRad = m_indexerPosition.getValue().in(Radians);
    inputs.velocityRadPerSec = m_indexerVelocity.getValue().in(RadiansPerSecond);
    inputs.appliedVolts = m_indexerAppliedVolts.getValue().in(Volts);
    inputs.currentAmps = m_indexerCurrent.getValue().in(Amps);
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_indexerMotor.setControl(m_voltageOut.withOutput(voltage));
  }
}
