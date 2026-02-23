// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final int kIndexerMotorID = 12;
  public static final int kBallPathMotorID = 0;

  // TODO: should be double
  public static final double shooter_kS = 0.1;
  public static final double shooter_kV = 0.12;
  public static final double shooter_kP = 0.11;
  public static final double shooter_kI = 0;
  public static final double shooter_kD = 0;

  public static final MotorOutputConfigs indexerConfig =
      new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);
  public static final MotorOutputConfigs ballPathConfig =
      new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);

  // TODO: Placeholder Value - rot/s canonical units
  public static final double shooterThreshold = 75;
}
