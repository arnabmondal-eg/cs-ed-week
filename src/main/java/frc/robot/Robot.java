// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;

/** A tank-drive exercise with live pose telemetry. */
public class Robot extends TimedRobot {
  private final XboxController driver = new XboxController(0);
  private final PWMSparkMax m_leftMotor = new PWMSparkMax(0);
  private final PWMSparkMax m_rightMotor = new PWMSparkMax(1);
  private final DrivePose drivePose = new DrivePose();

  /** Called once at the beginning of the robot program. */
  public Robot() {
    // We need to invert one side of the drivetrain so that positive voltages
    // result in both sides moving forward. Depending on how your robot's
    // gearbox is constructed, you might have to invert the left side instead.
    m_rightMotor.setInverted(true);
  }

  @Override
  public void teleopPeriodic() {
    double right = 0;   // input from the right joystick
    double left = 0;    // input from the left joystick

    /**
     * The maximum voltage supported by out motors in volts
     * Note: The motors can take 12.0V to move forward at max speed, or -12.0V to move backwards at max speed
     */
    final double MAX_VOLTAGE = 12.0;


    /*
      * Step #1
      * Get stick values bellow
      * Options; driver.getLeftX(), driver.getLeftY(), driver.getRightX(), driver.getRightY()
      * Which one gives us the up and down motion of each stick?
    */

     left = 0;    // replace 0 with the sticks up and down
     right = 0;

    /*
      * Step #2
      * Convert the raw stick value, which ranges from -1.0 - 1.0, to voltage
      * A value of 1.0 should result in the maximum voltage
      * A value of -1.0 should result in the maximum voltage, but negative (so we go backwards!)
    */

    left = 0;    // hint: you need the MAX_VOLTAGE constant!
    right = 0;

    /*
      * Step #3
      * Add a slow mode!
      * Check the the button (a) is being pressed, if so, half the maximum voltage
      * you can use driver.getAButton(), this returns a boolean (either true or false)
    */
    if(true) {    // replace the "true" in the parenthesis with the button state
      left = 0;
      right = 0;
    }


    /* DONT TOUCH!!!! */
    m_leftMotor.setVoltage(-left);
    m_rightMotor.setVoltage(-right);
  }

  @Override
  public void robotPeriodic() {
    // Track wheel movement even while the robot is disabled.
    drivePose.update();
  }

  @Override
  public void simulationPeriodic() {
    // getVoltage() accounts for motor inversion, so positive voltage moves either wheel forward.
    drivePose.updateSimulation(
        isTeleopEnabled() ? m_leftMotor.getVoltage() : 0.0,
        isTeleopEnabled() ? m_rightMotor.getVoltage() : 0.0,
        getPeriod());
  }
}
