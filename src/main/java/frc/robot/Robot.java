package frc.robot;

import static org.wpilib.units.Units.Volts;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import org.wpilib.command2.Command;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.command2.CommandScheduler;
import frc.robot.sim.SimSmoke;

/**
 * Robot lifecycle and logging setup. Robot behavior belongs in {@link RobotContainer}.
 *
 * <p>Logs are AdvantageKit .wpilog files, read by AdvantageScope and by the 9584-log-analyzer
 * repo. What gets logged, and the names the analyzer depends on, are in docs/logging.md.
 */
public class Robot extends LoggedRobot {
    /**
     * Logs go to a USB stick, which Systemcore mounts at /U (AdvantageKit writes to /U/logs). They
     * never go to Systemcore's own storage.
     */
    private static final String kUsbMount = "/U";
    /** AdvantageKit waits this long after boot for the stick to mount, then gives up on logging. */
    private static final double kUsbMountTimeoutSec = 15.0;
    private final Alert noUsbLogAlert = new Alert("NoUsbLog",
        "No USB stick in the Systemcore. NO LOG IS BEING RECORDED this session. Insert one and restart robot code.",
        Level.HIGH);
    private final double bootTimeSec = Timer.getMonotonicTimestamp();
    private boolean usbMounted = false;

    private final RobotContainer robotContainer;
    /** Systemcore CAN port the REV PDH is wired to. */
    private static final CANPort kPowerBus = CANPort.CAN_S0;
    private final PowerDistribution pdh = new PowerDistribution(kPowerBus, 1, ModuleType.REV);
    private Command autonomousCommand;

    public Robot() {
        configureLogging();
        robotContainer = new RobotContainer();
        RobotController.setBrownoutVoltages(Volts.of(6.1), Volts.of(6.8));
        if (RobotBase.isSimulation()) {
            DriverStationBackend.silenceJoystickConnectionAlert(true);
        }
    }

    private void configureLogging() {
        Logger.recordMetadata("ProjectName", "9584-skeleton-robot");
        Logger.recordMetadata("Robot", RobotBase.isReal() ? "Real" : "Simulation");

        // On the robot this is the USB stick (/U/logs); in simulation it is logs/ in the project.
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        Logger.start();
    }

    /** The stick can mount a few seconds after robot code starts, so keep looking until AdvantageKit gives up. */
    private void checkUsbLog() {
        if (RobotBase.isSimulation() || usbMounted
            || Timer.getMonotonicTimestamp() - bootTimeSec > kUsbMountTimeoutSec) {
            return;
        }
        try (var mounts = Files.lines(Path.of("/proc/mounts"))) {
            usbMounted = mounts.map(line -> line.split("\\s+"))
                .anyMatch(f -> f.length >= 2 && f[1].equalsIgnoreCase(kUsbMount));
        } catch (IOException | UncheckedIOException ex) {
            usbMounted = false;
        }
        noUsbLogAlert.set(!usbMounted);
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
        Telemetry.log("Commands", CommandScheduler.getInstance());
        checkUsbLog();
        logPowerAndCan();
    }

    /** Read by the analyzer's power check (battery sag vs current, brownouts). */
    private void logPowerAndCan() {
        Logger.recordOutput("Power/TotalCurrent", pdh.getTotalCurrent());
        Logger.recordOutput("Power/Voltage", pdh.getVoltage());

        var canStatus = RobotController.getCANStatus(kPowerBus);
        Logger.recordOutput("CAN/BusUtilization", canStatus.percentBusUtilization);
        Logger.recordOutput("CAN/BusOffCount", canStatus.busOffCount);
        Logger.recordOutput("CAN/TxFullCount", canStatus.txFullCount);
        Logger.recordOutput("CAN/ReceiveErrorCount", canStatus.receiveErrorCount);
        Logger.recordOutput("CAN/TransmitErrorCount", canStatus.transmitErrorCount);
    }

    @Override
    public void disabledInit() {
        robotContainer.onDisable();
    }

    @Override
    public void disabledPeriodic() {
        robotContainer.whileDisabled();
    }

    @Override
    public void autonomousInit() {
        // The auto's first path resets the pose to its own start point (BLine withPoseReset).
        autonomousCommand = robotContainer.getAutonomousCommand();
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopInit() {
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
            autonomousCommand = null;
        }
    }

    @Override
    public void utilityInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    private SimSmoke simSmoke;

    @Override
    public void simulationInit() {
        if (SimSmoke.requested()) {
            simSmoke = new SimSmoke(robotContainer::getSimTruePose);
        }
    }

    @Override
    public void simulationPeriodic() {
        if (simSmoke != null) {
            simSmoke.periodic();
        }
    }
}
