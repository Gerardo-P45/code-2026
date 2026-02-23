package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants;
import frc.robot.subsystems.ballpath.BallPath;
import frc.robot.subsystems.indexer.Indexer;

public class ShooterCommands {
  BallPath m_ballPath;
  Indexer m_indexer;

  public ShooterCommands(BallPath ballPath, Indexer indexer) {
    m_ballPath = ballPath;
    m_indexer = indexer;
  }

  public Command runShooter() {
    // Use 0.8 for gym 0.5 for inside testing
    return m_ballPath
        .ballPathRun()
        .alongWith(
            new WaitUntilCommand(() -> m_ballPath.getVelocity() > Constants.shooterThreshold)
                .andThen(m_indexer.indexerRunBackwards()));
  }

  public Command stopShooter() {
    return Commands.sequence(m_ballPath.ballPathStop(), m_indexer.indexerStop());
  }
}
