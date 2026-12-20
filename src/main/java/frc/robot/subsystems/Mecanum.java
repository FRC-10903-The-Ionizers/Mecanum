package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.MecanumDriveKinematics;
import edu.wpi.first.math.kinematics.MecanumDriveOdometry;
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions;
import edu.wpi.first.math.util.Units;

public class Mecanum extends SubsystemBase {
    /**
     * Swerve subsystem for the robot.
     * 
     * @since 2025-10
     */
    private MecanumDrive MecanumDrive;

    public static final PIDController xController = Constants.DriveConstants.kXController;
    public static final PIDController yController = Constants.DriveConstants.kYController;
    public static final PIDController headingController = Constants.DriveConstants.kHeadingController;

    private final SlewRateLimiter xLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_X);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(Constants.DriveConstants.kDRIVE_SLEW_RATE_Y);
    private final SlewRateLimiter rotateLimiter = new SlewRateLimiter(
            Constants.DriveConstants.kDRIVE_SLEW_RATE_ROTATION);

    Translation2d frontLeftOffset = new Translation2d(0.291465, 0.1905);
    Translation2d frontRightOffset = new Translation2d(0.291465, -0.1905);
    Translation2d backLeftOffset = new Translation2d(-0.291465, 0.1905);
    Translation2d backRightOffset = new Translation2d(-0.291465, -0.1905);

    private SparkMax frontLeft = new SparkMax(Constants.DriveConstants.kFrontLeftDriveMotorID, MotorType.kBrushless);
    private SparkMax frontRight = new SparkMax(Constants.DriveConstants.kFrontRightDriveMotorID, MotorType.kBrushless);
    private SparkMax rearLeft = new SparkMax(Constants.DriveConstants.kRearLeftDriveMotorID, MotorType.kBrushless);
    private SparkMax rearRight = new SparkMax(Constants.DriveConstants.kRearRightDriveMotorID, MotorType.kBrushless);

    private final Pose2d currentPose = new Pose2d();

    //Please make these constants after testing
    private final double wheelCircumference = Math.PI * Units.inchesToMeters(6);
    private final double gearRatio = 25.0/26.0; //Could be 26/25 asw

    private final MecanumDriveWheelPositions wheelPositions = new MecanumDriveWheelPositions(
            (frontLeft.getEncoder().getPosition()/gearRatio) * wheelCircumference,
            (frontRight.getEncoder().getPosition()/gearRatio) * wheelCircumference,
            (rearLeft.getEncoder().getPosition()/gearRatio) * wheelCircumference,
            (rearRight.getEncoder().getPosition()/gearRatio) * wheelCircumference);

    private final MecanumDriveKinematics kinematics = new MecanumDriveKinematics(
        frontLeftOffset,
        frontRightOffset,
        backLeftOffset,
        backRightOffset 
    );

    private final MecanumDriveOdometry mecanumOdometry = new MecanumDriveOdometry(kinematics, new Rotation2d(), wheelPositions);
    //REPLACE ROTATION 2D WITH ACTUAL GYRO THING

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

    public double applyDeadzone(double input) {
        return Math.abs(input) > 0.1 ? input : 0;
    }

    private double applyExponentialCurve(double input) {
        // Square the input while preserving the sign for smoother, more precise control
        return Math.copySign(input * input, input);
    }

    public MecanumDriveWheelPositions getWheelPositions(){
        return new MecanumDriveWheelPositions(
            (frontLeft.getEncoder().getPosition()/gearRatio) * wheelCircumference,
            (frontRight.getEncoder().getPosition()/gearRatio) * wheelCircumference,
            (rearLeft.getEncoder().getPosition()/gearRatio) * wheelCircumference,
            (rearRight.getEncoder().getPosition()/gearRatio) * wheelCircumference);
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

        MecanumDrive.driveCartesian(ySpeed, xSpeed, rotation);
    }

    public void driveRaw(double xSpeed, double ySpeed, double rotation) {
        MecanumDrive.driveCartesian(xSpeed, ySpeed, rotation);
    }

    public void stop() {
        rearLeft.stopMotor();
        rearRight.stopMotor();
        frontLeft.stopMotor();
        frontRight.stopMotor();
    }



    public void followTrajectory(SwerveSample sample) {

        Pose2d pose = getPose();

        ChassisSpeeds speeds = new ChassisSpeeds(
                sample.vx + xController.calculate(pose.getX(), sample.x),
                sample.vy + yController.calculate(pose.getY(), sample.y),
                sample.omega + headingController.calculate(pose.getRotation().getRadians(), sample.heading));

        double xSpeed = speeds.vxMetersPerSecond;
        double ySpeed = speeds.vyMetersPerSecond;
        double rotation = speeds.omegaRadiansPerSecond;

        drive(xSpeed, ySpeed, rotation);
    }

}