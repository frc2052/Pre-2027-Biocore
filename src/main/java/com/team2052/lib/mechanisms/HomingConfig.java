package com.team2052.lib.mechanisms;

import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.*;

public class HomingConfig {

  public static final HomingConfig DEFAULT = new HomingConfig();

  public Angle encoderHomedPosition = Degrees.of(0);
  public Current currentHomingThreshold = Amps.of(10);
  public AngularVelocity velocityHomingThreshold = RadiansPerSecond.of(0.5);

  public double openLoopHomingSpeed = -0.1;
}
