// Copyright (c) 2026 FRC Team 2052 - KnightKrawler
// https://github.com/frc2052/Pre-2027-Biocore
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import com.team2052.lib.mechanisms.PeriodicMechanism;
import com.team2052.lib.util.RobotInfo;
import first.robot.mechanisms.drive.DrivetrainMechanism;
import first.robot.utils.FieldConstants;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.wpilib.driverstation.DriverStationDisplay;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.fields.Fields;
import org.wpilib.system.Timer;

/**
 * The methods in this class are called automatically as described in the OpModeRobot documentation.
 * OpMode classes anywhere in the package (or sub-packages) where this class is located are
 * automatically registered to display in the Driver Station. If you change the name of this class
 * or the package after creating this project, you must also update the Main.java file in the
 * project.
 */
public class Robot extends LoggedOpModeRobot {
  private final RobotContainer robotContainer = RobotContainer.getInstance();
  private String currentOpMode;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    super(Constants.MAIN_LOOP_PERIOD.in(Seconds));

    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();

    currentOpMode = super.getOpMode();
    Fields loadingConstants = FieldConstants.FIELD;
    DriverStationDisplay.addKeyedLine(
        "Loading Constants",
        "Loading field constants to parse JSON: " + loadingConstants.toString());
  }

  /** This function is called exactly once when the DS first connects. */
  @Override
  public void driverStationConnected() {
    if (RobotInfo.isInMatch()) {
      String matchName = RobotInfo.getMatchType().toString();
      matchName = matchName.substring(0, 1) + matchName.substring(1).toLowerCase();
      DriverStationDisplay.addKeyedLine(
          "Connection",
          "Welcome to "
              + matchName
              + " Match "
              + RobotInfo.getMatchNumber()
              + " at The "
              + RobotInfo.getEventName()
              + "!");
    } else {
      DriverStationDisplay.addKeyedLine(
          "Connection", "You are now connected to [2027 Biocore Robot Name].");
    }
  }

  /**
   * This function is called periodically anytime when no opmode is selected, including when the
   * Driver Station is disconnected.
   */
  @Override
  public void nonePeriodic() {}

  /** Function called once when the robot becomes disabled. */
  @Override
  public void disabledInit() {}

  /** Function called periodically while the robot is disabled. */
  @Override
  public void disabledPeriodic() {}

  /** Function called once when the robot exits disabled state. */
  @Override
  public void disabledExit() {}

  @Override
  public void robotPeriodic() {
    double periodicStartTime = Timer.getMonotonicTimestamp();
    String opMode = super.getOpMode();

    if (!opMode.equals(currentOpMode)) {
      robotContainer.configureBindings(opMode);
      currentOpMode = opMode;
    }

    DrivetrainMechanism drivetrain = DrivetrainMechanism.getInstance();

    drivetrain.inputPeriodic();
    PeriodicMechanism.runAllInputPeriodics();
    RobotState.getInstance()
        .robotStateInputPeriodic(); // Robot state periodics should always run last as they pull
    // data from other periodic mechanisms
    drivetrain.loggingPeriodic();
    PeriodicMechanism.runAllLoggingPeriodics();
    RobotState.getInstance().robotStateLoggingPeriodic();
    drivetrain.outputPeriodic();
    PeriodicMechanism.runAllOutputPeriodics();
    double periodicStopTime = Timer.getMonotonicTimestamp();

    Logger.recordOutput("Periodic Loop Timing (ms)", (periodicStartTime - periodicStopTime) * 1000);
    if (periodicStopTime - periodicStartTime > Constants.MAIN_LOOP_PERIOD.in(Seconds)) {
      DriverStationErrors.reportWarning(
          "Periodic Loop Timing ran for "
              + (periodicStopTime - periodicStartTime) * 1000
              + " ms. The main loop period should only be "
              + Constants.MAIN_LOOP_PERIOD.in(Milliseconds)
              + " ms.",
          false);
    }
  }
}
