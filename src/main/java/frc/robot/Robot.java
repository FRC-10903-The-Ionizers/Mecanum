package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.DrivingCommands.DriveCommand;
import frc.robot.subsystems.Mecanum;
import frc.robot.util.Controller;

public class Robot extends TimedRobot {

    private RobotContainer robotContainer;
    private final Timer timer = new Timer();

    public Robot(){
        /**
         * Robot constructor for the robot.
         * 
         * @args None
         * @author Vibhav Ganesan, Max Clemetson, Jake Xie, Justin Baratta, Siddhartha Hiremath
         * @since 2025-10
         * @return void
         */
        System.out.println("Robot initializing");
        robotContainer = new RobotContainer();
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
    }

    @Override
    public void autonomousInit() {
        /**
         * Schedules the autonomous command, runs automatically when the robot is in autonomous mode.
         * 
         * @args None
         * @author Jake Xie & Justin Baratta
         * @since 2026-01
         * @return void
         */
        timer.restart();



    }
    

    @Override
    public void autonomousPeriodic() {
        /**
         * @todo Remove this unless needed
         */
    }

    @Override
    public void teleopInit() {
        /**
         * Initializes the teleop mode.
         * 
         * @args None
         * @author Max Clemetson & Jake Xie
         * @since 2025-10
         * @return void
         */
        Mecanum mecanum = robotContainer.getMecanum();
        Controller controller = robotContainer.getController();
        DriveCommand driveCommand = new DriveCommand(controller::getLeftX, controller::getLeftY, controller::getRightX, mecanum);

        mecanum.setDefaultCommand(driveCommand);
    }

    @Override
    public void teleopPeriodic() {
        /**
         * @todo Remove this unless needed
         */
    }

    @Override
    public void teleopExit() {
        /**
         * Exits the teleop mode, runs when the robot is no longer in teleop mode.
         * 
         * @args None
         * @author Max Clemetson & Jake Xie
         * @since 2025-10
         * @return void
         */
        Mecanum mecanum = robotContainer.getMecanum();
        mecanum.removeDefaultCommand();
    }

}
