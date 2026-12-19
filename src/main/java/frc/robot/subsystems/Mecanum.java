package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Mecanum extends SubsystemBase {
  /**
   * Swerve subsystem for the robot.
   * 
   * @since 2025-10
   */
  private MecanumDrive mecanumDrive;

  private final SlewRateLimiter xLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_X);
  private final SlewRateLimiter yLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_Y);
  private final SlewRateLimiter rotateLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_ROTATION);

  private SparkMax frontLeft = new SparkMax(Constants.DriveConstants.kFrontLeftDriveMotorID, MotorType.kBrushless);
  private SparkMax frontRight = new SparkMax(Constants.DriveConstants.kFrontRightDriveMotorID, MotorType.kBrushless);
  private SparkMax rearLeft = new SparkMax(Constants.DriveConstants.kRearLeftDriveMotorID, MotorType.kBrushless);
  private SparkMax rearRight = new SparkMax(Constants.DriveConstants.kRearRightDriveMotorID, MotorType.kBrushless);

  public Mecanum() {

    /**
     * Vibhav Ganesan
     * 
     * @args None
     * @since 2025-10
     * @return void
     */
    configureMotorControllers();
    mecanumDrive = new MecanumDrive(frontLeft, rearLeft, frontRight, rearRight);
  }

  public void configureMotorControllers() {
      SparkMaxConfig leftConfig = new SparkMaxConfig();
      leftConfig.inverted(false);

      SparkMaxConfig rightConfig = new SparkMaxConfig();
      rightConfig.inverted(true);

      frontLeft.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      rearLeft.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      frontRight.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      rearRight.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }


  public void periodic() {
    // nothing
  }

  public double applyDeadzone(double input) {
    return Math.abs(input) > 0.1 ? input : 0;
  }

  private double applyExponentialCurve(double input) {
    // Square the input while preserving the sign for smoother, more precise control
    return Math.copySign((input * input-0.01)/0.99, input);
  }

  public void drive(double xSpeed, double ySpeed, double rotation) {
    xSpeed = applyDeadzone(xSpeed);
    ySpeed = applyDeadzone(ySpeed);
    rotation = applyDeadzone(rotation);

    xSpeed = applyExponentialCurve(xSpeed);
    ySpeed = applyExponentialCurve(ySpeed);
    rotation = applyExponentialCurve(rotation);

    xSpeed = xLimiter.calculate(xSpeed * Constants.DriveConstants.kDRIVE_MAX_SPEED);
    ySpeed = yLimiter.calculate(ySpeed * Constants.DriveConstants.kDRIVE_MAX_SPEED);
    rotation = rotateLimiter.calculate(rotation * Constants.DriveConstants.kDRIVE_MAX_SPEED);

    mecanumDrive.driveCartesian(xSpeed, ySpeed, rotation);
  }

  public void driveRaw(double xSpeed, double ySpeed, double rotation) {
    mecanumDrive.driveCartesian(xSpeed, ySpeed, rotation);
  }

  public void stop() {
    rearLeft.stopMotor();
    rearRight.stopMotor();
    frontLeft.stopMotor();
    frontRight.stopMotor();
  }
}