// Copyright (c) 2026 FRC Team 2052 - KnightKrawler
// https://github.com/frc2052/Pre-2027-Biocore
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package com.team2052.lib.mechanisms;

import static org.wpilib.units.Units.*;

import com.team2052.lib.commands.CommandBuilder;
import com.team2052.lib.helpers.MathHelpers;
import com.team2052.lib.util.DelayedBoolean;
import org.wpilib.command3.Command;
import org.wpilib.system.Timer;

public abstract class ServoMechanismWithHoming extends ServoMechanism {

  protected final HomingConfig homingConfig;

  protected boolean isHoming = false;
  private boolean initializeHoming =
      false; // true when homing should be initialized, false when it has been.

  private final DelayedBoolean velocityHomingDelay =
      new DelayedBoolean(Timer.getMonotonicTimestamp(), 0.1);
  private final DelayedBoolean currentHomingDelay =
      new DelayedBoolean(Timer.getMonotonicTimestamp(), 0.1);

  public ServoMechanismWithHoming(ServoMechanismConfig constants, HomingConfig homingConfig) {
    super(constants);
    this.homingConfig = homingConfig;
  }

  /**
   * Triggers the homing sequence. NOTE: Once started, the sequence cannot be canceled, and nothing
   * else can control the motor until the sequence is complete.
   */
  public void home() {
    isHoming = true;
    initializeHoming = true;
  }

  /**
   * Creates an instant command that runs the {@link ServoMechanismWithHoming#home()} method.
   *
   * @return The homing command.
   */
  public Command homeCommand() {
    return CommandBuilder.instant(() -> home(), this).named("Home " + name + " Command");
  }

  @Override
  public void outputPeriodic() {
    super.outputPeriodic();
    if (isHoming) {
      if (initializeHoming) {

        // Disable soft limits while homing, so that the motor can move to the homing
        // position without being limited by the soft limits.
        leader
            .getConfigurator()
            .apply(
                leaderConfig
                    .SoftwareLimitSwitch
                    .withReverseSoftLimitEnable(false)
                    .withForwardSoftLimitEnable(false));
        initializeHoming = false;
      }

      // Makes sure that the motor is always moving in the correct direction for
      // homing, no matter what other control methods are being used.
      setOpenLoop(homingConfig.openLoopHomingSpeed);

      // Checks if the motor is stopped and pulling a high current, which indicates
      // that it has hit the homing position. If so, it resets the encoder to the
      // homing position and stops homing.
      if (velocityHomingDelay.update(
              Timer.getMonotonicTimestamp(),
              MathHelpers.epsilonEquals(
                  leader.getVelocity().getValue().in(RotationsPerSecond),
                  0.0,
                  homingConfig.velocityHomingError.in(RotationsPerSecond)))
          && currentHomingDelay.update(
              Timer.getMonotonicTimestamp(),
              leader.getTorqueCurrent().getValue().abs(Amps)
                  >= homingConfig.currentHomingThreshold.in(Amps))) {
        resetMotorEncoderTo(homingConfig.encoderHomedPosition);

        isHoming = false;
        velocityHomingDelay.update(Timer.getMonotonicTimestamp(), false);
        currentHomingDelay.update(Timer.getMonotonicTimestamp(), false);

        // Re-enable soft limits after homing is complete (if they were enabled in the
        // constants)
        leader
            .getConfigurator()
            .apply(
                leaderConfig
                    .SoftwareLimitSwitch
                    .withReverseSoftLimitEnable(servoConfig.reverseSoftLimitEnable)
                    .withForwardSoftLimitEnable(servoConfig.forwardSoftLimitEnable));
      }
    }
  }
}
