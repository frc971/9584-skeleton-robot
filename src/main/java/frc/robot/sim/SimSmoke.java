package frc.robot.sim;

import java.io.ByteArrayOutputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.system.Timer;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.RawPublisher;

/**
 * A scripted 20-second "match" in simulation, with no Driver Station and no GUI, that leaves a
 * real .wpilog behind. It exists to check the log format against the 9584-log-analyzer:
 *
 * <pre>
 *   ./gradlew simSmoke                       # writes logs/akit_*.wpilog
 *   python3 ../9584-log-analyzer/tools/match_report.py logs/&lt;that file&gt; --robot ../9584-log-analyzer/robot/2027.toml
 * </pre>
 *
 * <p>It runs the "Example Forward 1m" BLine auto (selected on the dashboard chooser, as a driver
 * would), then drives teleop with the driver controller through the real TeleopDrive command, and publishes fake
 * Limelight frames in the same format and on the same NetworkTables topic a real Limelight 4 uses, so
 * the whole vision path (Limelight's library, filter, weighting, logging) runs. The fake camera includes the 2026
 * mttd q8 bad solve (field center, facing 0 degrees) and wild single-tag estimates, so rejections
 * show up in the log.
 *
 * <p>Off unless the SIM_SMOKE environment variable is set; it can never run on a real robot
 * because Robot only calls it from simulationPeriodic.
 */
public final class SimSmoke {
    public static boolean requested() {
        return System.getenv("SIM_SMOKE") != null;
    }

    private static final String kCamera = "limelight-front";
    /** Selected on the dashboard chooser exactly as a driver would, by its display name. */
    private static final String kAuto = "Example Forward 1m";
    private static final double kAutoStart = 2.0;
    private static final double kAutoEnd = 6.0;
    private static final double kTeleopStart = 7.0;
    private static final double kTeleopEnd = 17.0;
    private static final double kExit = 20.0;

    private final Supplier<Pose2d> truePose;
    private final XboxControllerSim driver = new XboxControllerSim(0);
    private final RawPublisher limelight = NetworkTableInstance.getDefault().getTable(kCamera)
        .getRawTopic("results_msgpack").publish("msgpack", PubSubOption.SEND_ALL);
    private final Random random = new Random(9584);
    private final Timer timer = new Timer();
    private long frameIndex = 0;

    public SimSmoke(Supplier<Pose2d> truePose) {
        this.truePose = truePose;
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setFmsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setMatchType(MatchType.QUALIFICATION);
        DriverStationSim.setMatchNumber(1);
        DriverStationSim.setEventName("SIMSMOKE");
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        NetworkTableInstance.getDefault().getTable("Tunables/Auto Mode/selected").getEntry("tune").setString(kAuto);
        timer.start();
        System.out.println("SimSmoke: scripted match starting");
    }

    public void periodic() {
        double t = timer.get();
        boolean auto = t >= kAutoStart && t < kAutoEnd;
        boolean teleop = t >= kTeleopStart && t < kTeleopEnd;
        DriverStationSim.setRobotMode(auto ? RobotMode.AUTONOMOUS : RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(auto || teleop);
        drive(teleop ? t - kTeleopStart : -1);
        DriverStationSim.notifyNewData();
        publishFakeLimelight(t);

        if (t >= kExit) {
            System.out.println("SimSmoke: done, closing log");
            Logger.end();
            System.exit(0);
        }
    }

    /**
     * Turn in place, strafe, stop (the auto already drove forward 1 m). Kept short and in open
     * floor near the blue wall, where maple-sim (when it is back) has no structures to drive into.
     */
    private void drive(double t) {
        double forward = 0, left = 0, rotate = 0;
        if (t >= 0.5 && t < 3.5) {
            rotate = 0.7;
        } else if (t >= 4 && t < 5) {
            left = -0.6;  // field-centric, toward the right-hand wall, away from the hub
        }
        // RobotContainer negates the sticks (stick up is negative Y on a real controller).
        driver.setLeftY(-forward);
        driver.setLeftX(-left);
        driver.setRightX(-rotate);
    }

    private void publishFakeLimelight(double t) {
        Pose2d pose = truePose.get();
        double x = pose.getX() + random.nextGaussian() * 0.03;
        double y = pose.getY() + random.nextGaussian() * 0.03;
        double yawDeg = pose.getRotation().getDegrees();
        int tags = 2;
        double dist = 2.5;
        double ambiguity = 0.05;

        double phase = t % 5.0;
        if (phase > 4.0 && phase < 4.4) {
            // 2026 mttd q8 bad solve: exactly field center, facing 0 degrees.
            x = 8.27;
            y = 4.03;
            yawDeg = 0.0;
        } else if (phase > 2.0 && phase < 2.2) {
            // Single-tag estimate 3 m off with the right heading.
            x += 3.0;
            tags = 1;
            dist = 4.0;
        }
        double[] robotPose = {x, y, 0, 0, 0, yawDeg};
        List<Object> fiducials = new ArrayList<>();
        for (int i = 0; i < tags; i++) {
            Map<String, Object> tag = new LinkedHashMap<>();
            tag.put("fID", i + 1);
            tag.put("ambig", ambiguity);
            tag.put("fielded", 1);
            fiducials.add(tag);
        }
        Map<String, Object> frame = new LinkedHashMap<>();
        frame.put("v", 1);
        frame.put("fidx", ++frameIndex);
        frame.put("pID", 0);
        frame.put("cl", 15.0); // capture latency, ms
        frame.put("tl", 10.0); // targeting latency, ms
        frame.put("botpose_wpiblue", robotPose);     // MegaTag1
        frame.put("botpose_orb_wpiblue", robotPose); // MegaTag2
        frame.put("botpose_tagcount", tags);
        frame.put("botpose_span", 0.5);
        frame.put("botpose_avgdist", dist);
        frame.put("botpose_avgarea", 0.2);
        frame.put("Fiducial", fiducials);
        frame.put("hw", Map.of("temp", 48.0, "cpu", 35.0, "ram", 41.0, "fps", 60.0));
        limelight.set(msgPack(frame));
    }

    /** Encodes a frame as MessagePack, the format Limelights send. */
    private static byte[] msgPack(Object value) {
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        try {
            write(new DataOutputStream(bytes), value);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        return bytes.toByteArray();
    }

    private static void write(DataOutputStream out, Object value) throws IOException {
        switch (value) {
            case Map<?, ?> map -> {
                out.writeByte(0xDE);
                out.writeShort(map.size());
                for (var entry : map.entrySet()) {
                    write(out, entry.getKey());
                    write(out, entry.getValue());
                }
            }
            case List<?> list -> {
                out.writeByte(0xDC);
                out.writeShort(list.size());
                for (Object item : list) {
                    write(out, item);
                }
            }
            case double[] array -> {
                out.writeByte(0xDC);
                out.writeShort(array.length);
                for (double d : array) {
                    write(out, d);
                }
            }
            case String text -> {
                byte[] utf8 = text.getBytes(StandardCharsets.UTF_8);
                out.writeByte(0xD9);
                out.writeByte(utf8.length);
                out.write(utf8);
            }
            case Double d -> {
                out.writeByte(0xCB);
                out.writeDouble(d);
            }
            case Number n -> {
                out.writeByte(0xD3);
                out.writeLong(n.longValue());
            }
            default -> throw new IllegalArgumentException("cannot encode " + value.getClass());
        }
    }
}
