package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.ballpath.BallPath;
import frc.robot.subsystems.indexer.Indexer;

public class IntakeCommands {
  Indexer m_indexer;
  BallPath m_ballPath;

  public IntakeCommands(BallPath ballPath, Indexer indexer) {
    m_indexer = indexer;
    m_ballPath = ballPath;
  }

  public Command runIntake() {
    return Commands.sequence(m_ballPath.ballPathRun(), m_indexer.indexerRun());
  }

  public Command stopIntake() {
    return Commands.sequence(m_ballPath.ballPathStop(), m_indexer.indexerStop());
  }
}
