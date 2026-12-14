// Copyright (c) 2026 FRC Team 2052 - KnightKrawler
// https://github.com/frc2052/Pre-2027-Biocore
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package com.team2052.lib.mechanisms;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

public abstract class ServoMechanismWithCANCoder extends ServoMechanism {
  private final CANcoder encoder;

  protected final CANCoderConfig encoderConfig;

  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final BaseStatusSignal[] encoderSignals;

  public ServoMechanismWithCANCoder(ServoMechanismConfig constants, CANCoderConfig encoderConfig) {
    super(constants);

    this.encoderConfig = encoderConfig;

    encoder = new CANcoder(encoderConfig.id.getFirst(), encoderConfig.id.getSecond());
    encoder.getConfigurator().apply(encoderConfig.config);
    positionSignal = encoder.getAbsolutePosition();
    velocitySignal = encoder.getVelocity();

    encoderSignals = new BaseStatusSignal[] {positionSignal, velocitySignal};

    encoder.optimizeBusUtilization();

    BaseStatusSignal.setUpdateFrequencyForAll(
        encoderConfig.statusSignalUpdateFrequency, encoderSignals);

    leaderConfig.Feedback.FeedbackRemoteSensorID = encoder.getDeviceID();
    leaderConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    leaderConfig.Feedback.SensorToMechanismRatio = constants.sensorToMechanismRatio;
    leaderConfig.Feedback.RotorToSensorRatio = constants.rotorToSensorRatio;
    leader.getConfigurator().apply(leaderConfig);
    encoder.setPosition(encoder.getAbsolutePosition().getValue());
  }

  @Override
  public void inputPeriodic() {
    BaseStatusSignal.refreshAll(encoderSignals);
    super.inputPeriodic();
  }

  public void resetEncoderTo(Angle newAngle) {
    encoder.setPosition(newAngle);
  }
}
