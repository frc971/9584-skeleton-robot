package frc.robot;

import static org.wpilib.units.Units.MetersPerSecond;

import java.util.List;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import frc.robot.Constants.Driving;
import frc.robot.Constants.Field;
import frc.robot.Constants.VisionConstants;
import frc.robot.auto.Autos;
import frc.robot.commands.TeleopDrive;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drivetrain;
import frc.robot.vision.LimelightCamera;
import frc.robot.vision.Vision;
import frc.robot.vision.VisionCamera;
import frc.robot.vision.VisionFilter;
import frc.robot.vision.VisionStdDevs;

/**
 * Builds the robot: subsystems, controller bindings, autos.
 *
 * <p>This skeleton has the parts that carry over every season (drivetrain, vision, driving,
 * autos). Add the season's mechanisms under subsystems/, bind them in {@link #configureBindings()},
 * and register the events your BLine paths trigger in {@link #registerAutoEvents()}. Buttons already
 * used: view (re-zero field-centric), right stick click (lock wheels), menu (save Limelight Rewind
 * video).
 */
public class RobotContainer {
    // Built directly rather than with TunerConstants.createDrivetrain(), which makes the generated
    // CommandSwerveDrivetrain without the team's additions.
    private final Drivetrain drivetrain = new Drivetrain(TunerConstants.DrivetrainConstants,
        TunerConstants.FrontLeft, TunerConstants.FrontRight, TunerConstants.BackLeft, TunerConstants.BackRight);
    private final Vision vision;
    private final Autos autos;
    private final SwerveTelemetry telemetry = new SwerveTelemetry(Driving.kMaxSpeed.in(MetersPerSecond));

    private final CommandXboxController driver = new CommandXboxController(0);

    public RobotContainer() {
        // WPILib 2027 applies its own 0.1 stick deadband by default. TeleopDrive shapes the sticks
        // itself (Constants.Driving), so turn WPILib's off or small stick movements are lost twice.
        driver.getController().setLeftXDeadband(0.0);
        driver.getController().setLeftYDeadband(0.0);
        driver.getController().setRightXDeadband(0.0);
        driver.getController().setRightYDeadband(0.0);

        vision = new Vision(
            buildCameras(),
            new VisionFilter(VisionFilter.Config.defaults(
                Field.kTagLayout.getFieldLength(), Field.kTagLayout.getFieldWidth())),
            new VisionStdDevs(VisionStdDevs.Config.defaults()),
            drivetrain);

        // Xbox axes are positive for down and right; the robot's are positive forward, left, and
        // counterclockwise, hence the minus signs.
        drivetrain.setDefaultCommand(new TeleopDrive(
            drivetrain,
            () -> -driver.getLeftY(),
            () -> -driver.getLeftX(),
            () -> -driver.getRightX()));
        drivetrain.registerTelemetry(telemetry::telemeterize);

        configureBindings();
        registerAutoEvents();
        autos = new Autos(drivetrain);
    }

    private static List<VisionCamera> buildCameras() {
        return VisionConstants.kCameras.stream()
            .map(c -> (VisionCamera) new LimelightCamera(c.name(), c.robotToCamera(), c.pipeline()))
            .toList();
    }

    private void configureBindings() {
        driver.view().onTrue(Commands.runOnce(drivetrain::seedFieldCentric).ignoringDisable(true));
        driver.rightStick().whileTrue(drivetrain.lockWheelsCommand());
        driver.menu().onTrue(vision.saveRewindCommand());

        // Season mechanisms: bind them here.
    }

    /**
     * What each BLine event trigger key does. Every {@code lib_key} used in a path file needs an
     * entry here, e.g. {@code Autos.registerEvent("intakeDown", intake.deployCommand());}
     */
    private void registerAutoEvents() {
    }

    public Command getAutonomousCommand() {
        return autos.getAutonomousCommand();
    }

    /** Where the simulated robot really is; SimSmoke builds its fake camera data from it. */
    public Pose2d getSimTruePose() {
        return drivetrain.odometryPose();
    }

    public void onDisable() {
        drivetrain.requestIdle();
        drivetrain.logStickyFaults();
    }

    public void whileDisabled() {
        drivetrain.requestIdle();
        autos.whileDisabled();
    }
}
