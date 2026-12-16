// Copyright (c) 2026 FRC Team 2052 - KnightKrawler
// https://github.com/frc2052/Pre-2027-Biocore
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package com.team2052.lib.mechanisms;

import static org.wpilib.units.Units.*;

import lombok.Getter;
import lombok.Setter;
import org.wpilib.units.measure.*;

public class HomingConfig {

  public static final HomingConfig DEFAULT = new HomingConfig();

  @Getter @Setter public Angle encoderHomedPosition = Degrees.of(0);
  @Getter @Setter public Current currentHomingThreshold = Amps.of(10);
  @Getter @Setter public AngularVelocity velocityHomingError = RadiansPerSecond.of(0.5);

  @Getter @Setter public double openLoopHomingSpeed = -0.1;

  /**
   * Sets the position to reset the motor's encoder to after homing has completed.
   *
   * @param angle The angle to reset the encoder to.
   * @return The config with the new homing position.
   */
  public HomingConfig withEncoderHomedPosition(Angle angle) {
    this.encoderHomedPosition = angle;
    return this;
  }

  /**
   * Sets the threshold for the current check.
   *
   * @param threshold The minimum current to accept the current position as the correct one for
   *     homing.
   * @return The config with the new current threshold.
   */
  public HomingConfig withCurrentHomingThreshold(Current threshold) {
    this.currentHomingThreshold = threshold;
    return this;
  }

  /**
   * Sets the acceptable error on the velocity check.
   *
   * @param error The acceptable error when checking that the motor's velocity is 0.
   * @return The config with the new error.
   */
  public HomingConfig withVelocityHomingError(AngularVelocity error) {
    this.velocityHomingError = error;
    return this;
  }

  /**
   * Sets the speed at which the motor will run in open loop when homing.
   *
   * @param speed The speed (from -1 to 1) that the homing command sends to the motor.
   * @return The config with the new homing speed.
   */
  public HomingConfig withOpenLoopHomingSpeed(double speed) {
    this.openLoopHomingSpeed = speed;
    return this;
  }
}
