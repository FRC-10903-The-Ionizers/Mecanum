package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import edu.wpi.first.math.kinematics.MecanumDriveKinematics;
import edu.wpi.first.math.kinematics.MecanumDriveOdometry;
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions;


public class Mecanum extends SubsystemBase {
    /**
     * Swerve subsystem for the robot.
     * 
     * @since 2025-10
     */
    private MecanumDrive MecanumDrive;


    private final SlewRateLimiter xLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_X);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_Y);
    private final SlewRateLimiter rotateLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_ROTATION);

  Translation2d m_frontLeftLocation = new Translation2d(0.381, 0.381);
  Translation2d m_frontRightLocation = new Translation2d(0.381, -0.381);
  Translation2d m_backLeftLocation = new Translation2d(-0.381, 0.381);
  Translation2d m_backRightLocation = new Translation2d(-0.381, -0.381);

    private SparkMax frontLeft = new SparkMax(Constants.DriveConstants.kFrontLeftDriveMotorID, MotorType.kBrushless);
    private SparkMax frontRight = new SparkMax(Constants.DriveConstants.kFrontRightDriveMotorID, MotorType.kBrushless);
    private SparkMax rearLeft = new SparkMax(Constants.DriveConstants.kRearLeftDriveMotorID, MotorType.kBrushless);
    private SparkMax rearRight = new SparkMax(Constants.DriveConstants.kRearRightDriveMotorID, MotorType.kBrushless);

    private RelativeEncoder frontLeftEncoder = frontLeft.getEncoder();
    private RelativeEncoder frontRightEncoder = frontRight.getEncoder();
    private RelativeEncoder rearLeftEncoder = rearLeft.getEncoder();
    private RelativeEncoder rearRightEncoder = rearRight.getEncoder();

    private final Pose2d robotPose = new Pose2d();

    private final MecanumDriveOdometry mecanumOdometry = new MecanumDriveOdometry();

    public Mecanum() {

            /**
         * Vibhav Ganesan
         * 
         * @args None
         * @since 2025-10
         * @return void
         */
        MecanumDrive = new MecanumDrive(frontLeft, rearLeft, frontRight, rearRight);
  }


    public void periodic() {
        // nothing
    }
    public double applyDeadzone(double input){
        return Math.abs(input) > 0.1 ? input : 0;
  }

  private double applyExponentialCurve(double input) {
    // Square the input while preserving the sign for smoother, more precise control
    return Math.copySign(input * input, input);
  }

    public void drive(double xSpeed, double ySpeed, double rotation){
        xSpeed = applyDeadzone(xSpeed);
        ySpeed = applyDeadzone(ySpeed);
        rotation = applyDeadzone(rotation);

        xSpeed = applyExponentialCurve(xSpeed);
        ySpeed = applyExponentialCurve(ySpeed);
        rotation = applyExponentialCurve(rotation);

        xSpeed = xLimiter.calculate(xSpeed * Constants.DriveConstants.kDRIVE_MAX_SPEED);
        ySpeed = yLimiter.calculate(ySpeed * Constants.DriveConstants.kDRIVE_MAX_SPEED);
        rotation = rotateLimiter.calculate(rotation * Constants.DriveConstants.kDRIVE_MAX_SPEED);

        MecanumDrive.driveCartesian(ySpeed, xSpeed, rotation);
    }

    public void driveRaw(double xSpeed, double ySpeed, double rotation){
    MecanumDrive.driveCartesian(xSpeed, ySpeed, rotation);
    }

    public void stop(){
        rearLeft.stopMotor();
        rearRight.stopMotor();
        frontLeft.stopMotor();
        frontRight.stopMotor();
  }

}