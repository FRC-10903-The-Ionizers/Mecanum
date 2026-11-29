package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DrivingCommands.DriveCommand;
import frc.robot.subsystems.Mecanum;
import frc.robot.util.Controller;

public class RobotContainer {

    /**
     * RobotContainer class for the robot.
     * 
     * @author Vibhav Ganesan, Max Clemetson, Jake Xie, Justin Baratta, Siddhartha Hiremath
     * @since 2025-10
     */
    private final Mecanum mecanum = new Mecanum();
    private final Controller controller = new Controller(0);
    CommandXboxController xboxController = new CommandXboxController(0);
    
    public RobotContainer() {
        /**
         * RobotContainer constructor for the robot.
         * 
         * @args None
         * @author Max Clemetson & Jake Xie
         * @since 2025-10
         * @return void
         */
        // configure all triggers
        configureBindings();
        mecanum.setDefaultCommand(
  new DriveCommand(
    () -> -controller.getLeftY(),
    () -> -controller.getLeftX(),
    () -> -controller.getRightX(),
    mecanum
  )
    );

        // send data to Elastic
    }

    // Remove controllerDrive() as it's replaced by commands

    public Mecanum getMecanum(){
        /**
         * Gets the swerve subsystem.
         * 
         * @args None
         * @author Max Clemetson & Jake Xie
         * @since 2025-10
         * @return Mecanum mecanum
         */
        return mecanum;
    }
    
    public Controller getController(){
        /**
         * Gets the controller.
         * 
         * @args None
         * @author Max Clemetson & Jake Xie
         * @since 2025-10
         * @return Controller controller
         */
        return controller;
    }

    private void configureBindings(){
        /**
         * Configures the bindings for the robot, add to this when u have more buttons that do stuff.
         * 
         * @args None
         * @author Max Clemetson & Jake Xie
         * @since 2025-10
         * @return void
         */
        // Bind aiming command to a button (e.g., A button)
        //xboxController.a().whileTrue(new TeleopAimDrive(swerve, controller, new Pose2d(0, 0, null))); // Pass appropriate target pose (angle doesn't matter for aim drive)

        // change gear commands
    
        // // Region triggers for scheduling commands
        // Trigger inRegion2 = new Trigger(() -> regionHandler.inRegion("region2", swerve.getPose()));

        // // Example: Schedule a command when entering region1
        //inBlueRegion.onFalse(Commands.runOnce(() -> System.out.println("Robot left blue-zone")));

        // inRegion2.onTrue(Commands.runOnce(() -> System.out.println("Robot entered region2")).andThen(/* Add specific command if needed */));
        // inRegion2.onFalse(Commands.runOnce(() -> System.out.println("Robot left region2")));

        // // Combined trigger example
        // inRegion1.and(inRegion2).onTrue(Commands.runOnce(() -> System.out.println("Robot is in both region1 and region2")));
    }
}