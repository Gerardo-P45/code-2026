package frc.robot.subsystems.ballpath;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants;

public class BallPathIOTalonFX implements BallPathIO {
  private final CANBus kCanBus = new CANBus();
  private final TalonFX m_ballPathMotor = new TalonFX(Constants.kBallPathMotorID, kCanBus);
  Debouncer m_ballPathDebounce = new Debouncer(0.5);

  /* Status signals */
  private final StatusSignal<Angle> m_ballPathPosition;
  private final StatusSignal<AngularVelocity> m_ballPathVelocity;
  private final StatusSignal<Voltage> m_ballPathAppliedVolts;
  private final StatusSignal<Current> m_ballPathCurrent;

  /* Voltage output */
  VoltageOut m_voltageOut = new VoltageOut(0);

  public BallPathIOTalonFX() {
    TalonFXConfigurator ballPathConfigurator = m_ballPathMotor.getConfigurator();
    tryUntilOk(5, () -> ballPathConfigurator.apply(Constants.ballPathConfig));

    var slot0Configs = new Slot0Configs();
    slot0Configs.kS = Constants.shooter_kS;
    slot0Configs.kV = Constants.shooter_kV;
    slot0Configs.kP = Constants.shooter_kP;
    slot0Configs.kI = Constants.shooter_kI;
    slot0Configs.kD = Constants.shooter_kD;
    tryUntilOk(5, () -> ballPathConfigurator.apply(slot0Configs));

    m_ballPathPosition = m_ballPathMotor.getPosition();
    m_ballPathVelocity = m_ballPathMotor.getVelocity();
    m_ballPathAppliedVolts = m_ballPathMotor.getMotorVoltage();
    m_ballPathCurrent = m_ballPathMotor.getStatorCurrent();

    m_ballPathMotor.setPosition(0);
  }

  @Override
  public void updateInputs(BallPathIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        m_ballPathPosition, m_ballPathVelocity, m_ballPathAppliedVolts, m_ballPathCurrent);
    inputs.connected = m_ballPathDebounce.calculate(m_ballPathMotor.isConnected());
    inputs.positionRad = m_ballPathPosition.getValue().in(Radians);
    inputs.velocityRadPerSec = m_ballPathVelocity.getValue().in(RadiansPerSecond);
    inputs.appliedVolts = m_ballPathAppliedVolts.getValue().in(Volts);
    inputs.currentAmps = m_ballPathCurrent.getValue().in(Amps);
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_ballPathMotor.setControl(m_voltageOut.withOutput(voltage));
  }
}
