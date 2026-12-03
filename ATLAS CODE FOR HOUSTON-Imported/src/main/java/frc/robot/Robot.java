// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.kauailabs.navx.frc.AHRS;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.PowerDistribution;

import frc.Mechanisms.CatzDrivetrain;

/**
 * The VM is configured to automatically run this class, and to call the
 * functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the
 * name of this class or
 * the package after creating this project, you must also update the
 * build.gradle file in the
 * project.
 */
public class Robot extends TimedRobot {
  // ----------------------------------------------------------------------------------------------
  // Shared Robot Components (e.g. not mechanism specific, such as PDH, NavX, etc)
  // ----------------------------------------------------------------------------------------------
  public static PowerDistribution PDH;

  public static AHRS navX;

  public static Timer currentTime;

  private XboxController xboxDrv;

  private final int XBOX_DRV_PORT = 0;

  public static final int DPAD_UP = 0;
  public static final int DPAD_DN = 180;
  public static final int DPAD_LT = 270;
  public static final int DPAD_RT = 90;

  // ---------------------------------------------------------------------------------------------
  // Mechanisms
  // ---------------------------------------------------------------------------------------------
  public static CatzDrivetrain drivetrain;

  /*-----------------------------------------------------------------------------------------
  *  
  *  robotXxx
  *
  *----------------------------------------------------------------------------------------*/
  /**
   * This function is run when the robot is first started up and should be used
   * for any
   * initialization code.
   */
  @Override
  public void robotInit() {

    // -----------------------------------------------------------------------------------------
    // Shared Robot Components (e.g. not mechanism specific)
    // -----------------------------------------------------------------------------------------
    PDH = new PowerDistribution();

    navX = new AHRS();
    navX.reset();

    xboxDrv = new XboxController(XBOX_DRV_PORT);

    currentTime = new Timer();

    // ----------------------------------------------------------------------------------------------
    // Mechanisms
    // ----------------------------------------------------------------------------------------------
    drivetrain = new CatzDrivetrain();

  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items
   * like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>
   * This runs after the mode specific periodic functions, but before LiveWindow
   * and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // ----------------------------------------------------------------------------------------------
    // Shuffleboard Data Display
    // ----------------------------------------------------------------------------------------------
    SmartDashboard.putNumber("NavX", navX.getAngle());
  }

  /*-----------------------------------------------------------------------------------------
  *  
  *  autonomousXxx
  *
  *----------------------------------------------------------------------------------------*/
  /**
   * This autonomous (along with the chooser code above) shows how to select
   * between different
   * autonomous modes using the dashboard. The sendable chooser code works with
   * the Java
   * SmartDashboard. If you prefer the LabVIEW Dashboard, remove all of the
   * chooser code and
   * uncomment the getString line to get the auto name from the text box below the
   * Gyro
   *
   * <p>
   * You can add additional auto modes by adding additional comparisons to the
   * switch structure
   * below with additional strings. If using the SendableChooser make sure to add
   * them to the
   * chooser code above as well.
   */
  @Override
  public void autonomousInit() {
    drivetrain.setBrakeMode();
    currentTime.reset();
    currentTime.start();
    navX.reset();
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {

  }

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
    currentTime.reset();
    currentTime.start();
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {
    drivetrain.cmdProcSwerve(xboxDrv.getLeftX(), xboxDrv.getLeftY(), xboxDrv.getRightX(), navX.getAngle(),
        xboxDrv.getRightTriggerAxis());

    if (xboxDrv.getStartButtonPressed()) {
      zeroGyro();
    }

  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
    currentTime.stop();
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {

  }

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {
  }

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
  }

  public void zeroGyro() {
    navX.setAngleAdjustment(-navX.getYaw());
  }

}