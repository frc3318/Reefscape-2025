package frc.robot;

import com.pathplanner.lib.events.EventTrigger;

import dev.doglog.DogLog;
import dev.doglog.DogLogOptions;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.commands.TeleopSwerve;
import frc.robot.subsystems.Swerve;
import frc.robot.subsystems.WinchSubsystem;
import frc.robot.subsystems.ShooterSubsystem;

public class RobotContainer {
	private static RobotContainer m_robotContainer = new RobotContainer();
	public boolean extakeTrigger = false;

	/* Controllers */
	public final CommandXboxController driver = new CommandXboxController(0);

	/* Drive Controls */
	private final int translationAxis = XboxController.Axis.kLeftY.value;
	private final int strafeAxis = XboxController.Axis.kLeftX.value;
 	private final int rotationAxis = XboxController.Axis.kRightX.value ;

	/* Limiters */
  	private final SlewRateLimiter translationLimiter = new SlewRateLimiter(5.0);
  	private final SlewRateLimiter strafeLimiter = new SlewRateLimiter(5.0);
  	private final SlewRateLimiter rotationLimiter = new SlewRateLimiter(5.0);


  	/* Subsystems */
  	public final Swerve s_Swerve = new Swerve();
	public final WinchSubsystem s_Winch = new WinchSubsystem();
	public final ShooterSubsystem s_Shooter = new ShooterSubsystem();

  	private RobotContainer() 
  	{
    DogLog.setOptions(
        new DogLogOptions()
        .withCaptureConsole(true)
        .withCaptureDs(true)
        .withCaptureNt(true)
        .withLogEntryQueueCapacity(1000)
        .withLogExtras(true)
	);

	new EventTrigger("Extake").onTrue(new InstantCommand(() -> s_Shooter.set(-0.7)));
	new EventTrigger("extake34").onTrue(new InstantCommand(() -> s_Shooter.set(-0.7)));
	new EventTrigger("extake34").onFalse(new InstantCommand(() -> s_Shooter.set(0)));
	new EventTrigger("Extake").onFalse(new InstantCommand(() -> s_Shooter.set(0)));

    s_Swerve.setDefaultCommand(
        new TeleopSwerve(
            s_Swerve,
            () -> translationLimiter.calculate(driver.getRawAxis(translationAxis)),
            () -> strafeLimiter.calculate(driver.getRawAxis(strafeAxis)),
            () -> rotationLimiter.calculate(driver.getRawAxis(rotationAxis)/2),
            () -> false
		)
	);

	configureButtonBindings();
  }

  	public static RobotContainer getInstance() {
    	return m_robotContainer;
  	}

	private void configureButtonBindings()
	{
		final Trigger lowShooter = driver.leftBumper();
		final Trigger highShooter = driver.rightBumper();
		final Trigger resetShooter = driver.rightTrigger();
		final Trigger doHang = driver.x();
		final Trigger resetHang = driver.b();

		lowShooter.onTrue(s_Shooter.lowShoot());
		lowShooter.onFalse(s_Shooter.stop());
		highShooter.onTrue(s_Shooter.highShooter());
		highShooter.onFalse(s_Shooter.stop());
		resetShooter.onTrue(s_Shooter.resetShooter());
		resetShooter.onFalse(s_Shooter.stop());
		doHang.onTrue(s_Winch.doHang());
		doHang.onFalse(s_Winch.stop());
		resetHang.onTrue(s_Winch.resetHang());
		resetHang.onFalse(s_Winch.stop());
	}
}