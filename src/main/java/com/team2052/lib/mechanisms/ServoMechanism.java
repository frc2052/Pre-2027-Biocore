// Copyright (c) 2026 FRC Team 2052 - KnightKrawler
// https://github.com/frc2052/Pre-2027-Biocore
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package com.team2052.lib.mechanisms;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/**
 * The ServoMechanism (previously ServeSubsystem) is an abstract class designed to be the superclass
 * of any other servo/positional mechanisms. Generally, these other mechanisms can be things like
 * intake pivots, elevators, or shooter hoods. If defining a mechanism that, when it boils down to a
 * motor running to a set position, this class is defined to be an abstraction of it.
 */
public abstract class ServoMechanism extends PeriodicMechanism {
  protected final TalonFX leader;
  protected final TalonFX[] followers;
  protected final TalonFXConfiguration leaderConfig;
  protected final TalonFXConfiguration[] followerConfigs;
  protected final ServoMechanismConfig servoConfig;

  protected ControlMode mode = ControlMode.OPEN_LOOP;
  protected double demand; // demand is either: open loop percent OR closed loop degrees

  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final BaseStatusSignal[] motorSignals;

  public ServoMechanism(ServoMechanismConfig servoConfig) {
    super(servoConfig.name);
    this.servoConfig = servoConfig;

    leader = new TalonFX(servoConfig.leaderTalonFXConfig.id, servoConfig.leaderTalonFXConfig.bus);
    followers = new TalonFX[servoConfig.followerTalonFXConfig.length];

    leaderConfig = new TalonFXConfiguration();
    followerConfigs = new TalonFXConfiguration[servoConfig.followerTalonFXConfig.length];

    leaderConfig.Feedback.FeedbackSensorSource = servoConfig.sensorMode;
    leaderConfig.Feedback.SensorToMechanismRatio = servoConfig.sensorToMechanismRatio;
    leaderConfig.Feedback.RotorToSensorRatio = servoConfig.rotorToSensorRatio;

    leaderConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
        servoConfig.softwareMax.in(Rotations);
    leaderConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = servoConfig.forwardSoftLimitEnable;
    leaderConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
        servoConfig.softwareMin.in(Rotations);
    leaderConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = servoConfig.reverseSoftLimitEnable;

    leaderConfig.Slot0.kP = servoConfig.slot0kP;
    leaderConfig.Slot0.kI = servoConfig.slot0kI;
    leaderConfig.Slot0.kD = servoConfig.slot0kD;
    leaderConfig.Slot0.kV = servoConfig.slot0kV;
    leaderConfig.Slot0.kA = servoConfig.slot0kA;
    leaderConfig.Slot0.kS = servoConfig.slot0kS;

    leaderConfig.Slot1.kP = servoConfig.slot1kP;
    leaderConfig.Slot1.kI = servoConfig.slot1kI;
    leaderConfig.Slot1.kD = servoConfig.slot1kD;

    leaderConfig.MotionMagic.MotionMagicCruiseVelocity = servoConfig.cruiseVelocity;
    leaderConfig.MotionMagic.MotionMagicAcceleration = servoConfig.acceleration;
    leaderConfig.MotionMagic.MotionMagicJerk = servoConfig.jerk;

    leaderConfig.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = servoConfig.rampRate;
    leaderConfig.OpenLoopRamps.VoltageOpenLoopRampPeriod = servoConfig.rampRate;
    leaderConfig.OpenLoopRamps.TorqueOpenLoopRampPeriod = servoConfig.rampRate;

    leaderConfig.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = servoConfig.rampRate;
    leaderConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod = servoConfig.rampRate;
    leaderConfig.ClosedLoopRamps.TorqueClosedLoopRampPeriod = servoConfig.rampRate;

    leaderConfig.CurrentLimits.SupplyCurrentLimit = servoConfig.supplyCurrentLimit.in(Amps);
    leaderConfig.CurrentLimits.SupplyCurrentLimitEnable = servoConfig.enableSupplyCurrentLimit;
    leaderConfig.CurrentLimits.StatorCurrentLimit = servoConfig.statorCurrentLimit.in(Amps);
    leaderConfig.CurrentLimits.StatorCurrentLimitEnable = servoConfig.enableStatorCurrentLimit;

    leaderConfig.Voltage.PeakForwardVoltage = servoConfig.maxOutput.in(Volts);
    leaderConfig.Voltage.PeakReverseVoltage = -servoConfig.maxOutput.in(Volts);

    leaderConfig.MotorOutput.PeakForwardDutyCycle = servoConfig.maxOutput.in(Volts) / 12.0;
    leaderConfig.MotorOutput.PeakReverseDutyCycle = -servoConfig.maxOutput.in(Volts) / 12.0;
    leaderConfig.MotorOutput.Inverted =
        (servoConfig.counterClockwisePositive
            ? InvertedValue.CounterClockwise_Positive
            : InvertedValue.Clockwise_Positive);
    leaderConfig.MotorOutput.NeutralMode = servoConfig.neutralMode; // Brake or Coast

    // Configure followers
    for (int i = 0; i < followers.length; ++i) {
      int lID = servoConfig.leaderTalonFXConfig.id; // Leader ID
      int fID = servoConfig.followerTalonFXConfig[i].id; // Follower ID
      CANBus fBus = servoConfig.followerTalonFXConfig[i].bus; // Follower CAN bus
      MotorAlignmentValue fAligned =
          servoConfig
              .followerTalonFXConfig[i]
              .alignmentValue; // If the motors rotate in the same direction or not

      if (!fBus.equals(servoConfig.leaderTalonFXConfig.bus)) {
        throw new RuntimeException("Leader and Follower TalonFXs must be on the same CAN bus.");
      }

      try (TalonFX followerMotor = new TalonFX(fID, fBus)) {
        followerMotor.clearStickyFaults();
        followerMotor.setControl(new Follower(lID, fAligned));

        followers[i] = followerMotor;
        TalonFXConfiguration followerConfig = new TalonFXConfiguration();
        followerMotor.getConfigurator().refresh(followerConfig);
        followerConfig.MotorOutput.NeutralMode = servoConfig.neutralMode;
        followerMotor.getConfigurator().apply(followerConfig);
        followerConfigs[i] = followerConfig;
        followerMotor.optimizeBusUtilization();
      }
    }

    leader.getConfigurator().apply(leaderConfig, servoConfig.timeout.in(Seconds));
    demand = 0.0;

    leader.optimizeBusUtilization();

    positionSignal = leader.getPosition();
    velocitySignal = leader.getVelocity();

    motorSignals = new BaseStatusSignal[] {positionSignal, velocitySignal};

    BaseStatusSignal.setUpdateFrequencyForAll(20.0, motorSignals);
  }

  /**
   * Get the current position of the leader motor
   *
   * @return The {@link Angle} of the leader motor
   */
  public Angle getPosition() {
    return positionSignal.getValue();
  }

  /**
   * Get the current velocity of the leader motor
   *
   * @return The {@link AngularVelocity} of the leader motor
   */
  public AngularVelocity getVelocity() {
    return velocitySignal.getValue();
  }

  /**
   * Get the current setpoint of the leader motor if in closed loop control
   *
   * @return degrees or NaN if in open loop
   */
  public double getSetpoint() {
    return (mode == ControlMode.MOTION_MAGIC || mode == ControlMode.POSITION_PID)
        ? demand
        : Double.NaN;
  }

  /** Set the leader motor's encoder position to zero */
  protected void zeroMotor() {
    leader.setPosition(0);
  }

  /**
   * Set the leader motor's encoder position to a specific {@link Angle}. This effectively "zeros"
   * the encoder.
   *
   * @param angle The {@link Angle} to set the encoder to
   */
  protected void resetMotorEncoderTo(Angle angle) {
    leader.setPosition(angle.in(Rotations));
  }

  /**
   * Set the leader motor to open loop control with a specific demand
   *
   * @param demand The demand value for open loop control (usually percent output)
   */
  protected void setOpenLoop(double demand) {
    this.demand = demand;
    if (mode != ControlMode.OPEN_LOOP) {
      mode = ControlMode.OPEN_LOOP;
    }
  }

  /**
   * Set the leader motor to Motion Magic control with a specific setpoint
   *
   * @param demand The setpoint {@link Angle} for Motion Magic control
   */
  protected void setSetpointMotionMagic(Angle demand) {
    this.demand = demand.in(Degrees);
    if (mode != ControlMode.MOTION_MAGIC) {
      mode = ControlMode.MOTION_MAGIC;
    }
  }

  /**
   * Set the leader motor to Position PID control with a specific setpoint
   *
   * @param demand The setpoint angle for Position PID control
   */
  protected void setSetpointPositionPID(Angle demand) {
    this.demand = demand.in(Degrees);
    if (mode != ControlMode.POSITION_PID) {
      mode = ControlMode.POSITION_PID;
    }
  }

  /** Stop the leader motor by setting open loop demand to 0 and stopping the motor */
  protected void stop() {
    setOpenLoop(0.0);
    leader.stopMotor();
  }

  /**
   * Get the current control mode of the leader motor
   *
   * @return The current control mode as a string, either "OPEN_LOOP", "MOTION_MAGIC", or
   *     "POSITION_PID"
   */
  protected String getControlMode() {
    return mode.toString();
  }

  /**
   * Get the current control mode of the leader motor as an enum
   *
   * @return The current {@link ControlMode} of the {@link ServoMechanism}
   */
  protected ControlMode getControlModeEnum() {
    return mode;
  }

  protected double getError() {
    if (mode == ControlMode.MOTION_MAGIC || mode == ControlMode.POSITION_PID) {
      return demand - getPosition().in(Degrees);
    } else {
      return Double.NaN;
    }
  }

  /** Write the current demand to the leader motor based on the control mode */
  protected void writeToMotor() {
    if (mode == ControlMode.MOTION_MAGIC) {
      leader.setControl(
          new MotionMagicExpoVoltage(demand / 360)
              .withSlot(servoConfig.motionMagicSlot)
              .withEnableFOC(false));
    } else if (mode == ControlMode.POSITION_PID) {
      leader.setControl(
          new PositionDutyCycle(demand / 360)
              .withSlot(servoConfig.positionSlot)
              .withEnableFOC(true));
    } else {
      leader.setControl(new DutyCycleOut(demand).withEnableFOC(true));
    }
  }

  @Override
  public void inputPeriodic() {
    BaseStatusSignal.refreshAll(motorSignals);
  }

  @Override
  public void outputPeriodic() {
    writeToMotor();
  }

  /**
   * Control modes for the servo subsystem
   *
   * <ul>
   *   <li>OPEN_LOOP: Open loop control
   *   <li>MOTION_MAGIC: Closed loop control using Motion Magic
   *   <li>POSITION_PID: Closed loop PID control
   * </ul>
   *
   * <p>Feedforward control (or “open-loop control”) refers to the class of algorithms which
   * incorporate knowledge of how the mechanism under control is expected to operate. Using this
   * “model” of operation, the control input is chosen to make the mechanism get close to where it
   * should be.
   *
   * <p>Feedback control (or “closed-loop control”) refers to the class of algorithms which use
   * sensors to measure what a mechanism is doing, and issue corrective commands to move a mechanism
   * from where it actually is, to where you want it to be.
   *
   * <p>https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/picking-control-strategy.html
   */
  protected enum ControlMode {
    OPEN_LOOP, // usually percent output
    MOTION_MAGIC,
    POSITION_PID
  }
}
