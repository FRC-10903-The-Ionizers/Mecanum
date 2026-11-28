package frc.robot.subsystems;

import java.io.File;
import java.util.function.Supplier;

import com.revrobotics.spark.SparkMax;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj.motorcontrol.MotorController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Constants;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import edu.wpi.first.math.filter.SlewRateLimiter;


public class Mecanum extends SubsystemBase {
    /**
     * Swerve subsystem for the robot.
     * 
     * @since 2025-10
     */
    private MecanumDrive MecanumDrive;
    private boolean initialized = false;
    private Field2d field = new Field2d();

    private final SlewRateLimiter xLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_X);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_Y);
    private final SlewRateLimiter rotateLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_ROTATION);

    private SparkMax frontLeft = new SparkMax(Constants.DriveConstants.kFrontLeftDriveMotorID, MotorType.kBrushless);
    private SparkMax frontRight = new SparkMax(Constants.DriveConstants.kFrontRightDriveMotorID, MotorType.kBrushless);
    private SparkMax rearLeft = new SparkMax(Constants.DriveConstants.kRearLeftDriveMotorID, MotorType.kBrushless);
    private  SparkMax rearRight = new SparkMax(Constants.DriveConstants.kRearRightDriveMotorID, MotorType.kBrushless);

    public Mecanum(
        SparkMax frontLeft,
        SparkMax frontRight,
        SparkMax rearLeft,
        SparkMax rearRight) {
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.rearLeft = rearLeft;
        this.rearRight = rearRight;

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