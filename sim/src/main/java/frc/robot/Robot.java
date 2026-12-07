package frc.robot;

import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.DataLogManager;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.Timer;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.hardware.hal.RobotMode;
import frc.robot.subsystems.drivetrain.SwerveDrive;

/**
 * Headless scenario runner. Env: SIM_SCENARIO, SIM_NOISE, SIM_SEED, SIM_LOG_DIR, SIM_LOG_NAME,
 * SIM_NT_PORT, SIM_SPEED (sim seconds per wall second, default 1), SIM_BLACKOUT (DARK/VISIBLE
 * seconds, both > 0: once driving starts, cameras alternate VISIBLE s on then DARK s off; frames
 * are kept or dropped by capture time). Waits for
 * gtsam-node to connect, sends the tag layout, then the true start pose as the prior, runs the
 * scenario, and exits.
 */
public class Robot extends TimedRobot {
    private enum Phase {
        WAIT_FOR_NODE,
        SEND_PRIOR,
        RUN,
        DONE
    }

    private final Scenario scenario = Scenario.fromEnv();
    private final SimNoise noise = SimNoise.fromEnv();
    private SwerveDrive drivetrain;
    private Vision vision;
    private final GtsamInterface gtsam = new GtsamInterface(noise);
    private final Timer phaseTimer = new Timer();
    private volatile Phase phase = Phase.WAIT_FOR_NODE;
    private int exitCode = 0;
    private Thread clockThread;
    private final double speed = Double.parseDouble(System.getenv().getOrDefault("SIM_SPEED", "1"));
    private final Blackout blackout = Blackout.parse(System.getenv("SIM_BLACKOUT"));
    // Drive start (1 s into RUN) on the photon capture-time clock (Timer.getTimestamp()); NaN before RUN
    private double driveStart = Double.NaN;
    // Set every RUN loop, but NT drops repeated values, so the log has it on change only: true at
    // each blackout start, false at each end. analyze.py reads it that way.
    private final BooleanPublisher blackoutPub =
            NetworkTableInstance.getDefault().getBooleanTopic("/sim/blackout").publish();

    public Robot() {
        // Own NT port per run so several sim+node pairs can run in parallel
        String port = System.getenv("SIM_NT_PORT");
        if (port != null) {
            int p4 = Integer.parseInt(port);
            var inst = NetworkTableInstance.getDefault();
            inst.stopServer();
            inst.startServer("", "", "", p4);
        }
        String dir = System.getenv().getOrDefault("SIM_LOG_DIR", "logs");
        String name =
                System.getenv()
                                .getOrDefault(
                                        "SIM_LOG_NAME",
                                        scenario.name().toLowerCase()
                                                + "_"
                                                + System.getenv().getOrDefault("SIM_NOISE", "none").replace(',', '+'))
                        + ".wpilog";
        new java.io.File(dir).mkdirs();
        DataLogManager.start(dir, name);
        DataLogManager.log("scenario=" + scenario + " noise: " + noise);

        drivetrain = new SwerveDrive(noise);
        vision = new Vision(noise);
        DataLogManager.log(vision.describe());
        drivetrain.resetPose(scenario.start, true);
        vision.resetSimPose(scenario.start);
        phaseTimer.start();
        if (speed != 1) startPacedClock();
    }

    /**
     * Run the sim clock at `speed` x wall time. stepTiming waits for the robot loop to finish its
     * iteration before advancing, so robot code never falls behind sim time; if the loop is slower
     * than the target pace, the sim just runs slower.
     */
    private void startPacedClock() {
        SimHooks.pauseTiming();
        clockThread =
                new Thread(
                        () -> {
                            long start = System.nanoTime();
                            for (long k = 1; ; k++) {
                                SimHooks.stepTiming(DEFAULT_PERIOD);
                                if (phase == Phase.DONE) {
                                    // Hand the clock back so the robot loop can exit cleanly
                                    SimHooks.resumeTiming();
                                    return;
                                }
                                long sleepNs = start + (long) (k * DEFAULT_PERIOD / speed * 1e9) - System.nanoTime();
                                if (sleepNs > 0) {
                                    try {
                                        Thread.sleep(sleepNs / 1_000_000, (int) (sleepNs % 1_000_000));
                                    } catch (InterruptedException e) {
                                        return;
                                    }
                                }
                            }
                        },
                        "sim-clock");
        clockThread.setDaemon(true);
        clockThread.start();
        DataLogManager.log("sim clock paced at " + speed + "x");
    }

    @Override
    public void simulationInit() {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    @Override
    public void robotPeriodic() {
        drivetrain.periodic();
        // Keep or drop each frame by when it was captured, not when it arrives (50 +- 15 ms later):
        // a frame captured in a blackout is dropped even if it arrives after it, and one captured
        // just before a blackout is still used when it arrives inside it
        var frames =
                vision.poll(
                        (pose, ts, stdDevs) -> {
                            if (isDarkAt(ts)) return;
                            drivetrain.addVisionMeasurement(pose, ts, stdDevs);
                            if (phase == Phase.RUN) gtsam.sendVisionEst(pose, ts);
                        });
        frames.removeIf(f -> isDarkAt(f.result().getTimestampSeconds()));

        // Exactly one gtsam-node per run: a second client (e.g. a node left over from another sweep
        // on this port) would publish estimates into this run's log
        int clients = NetworkTableInstance.getDefault().getConnections().length;
        if (phase != Phase.DONE && clients > 1) {
            fail(clients + " NT clients connected, expected one gtsam-node");
        }

        switch (phase) {
            case WAIT_FOR_NODE -> {
                if (NetworkTableInstance.getDefault().getConnections().length > 0) {
                    DataLogManager.log("gtsam-node connected; sending layout");
                    gtsam.sendLayout(Constants.Vision.kTagLayout);
                    next(Phase.SEND_PRIOR);
                } else if (phaseTimer.hasElapsed(60)) {
                    fail("gtsam-node never connected");
                }
            }
            case SEND_PRIOR -> {
                // Give the node time to apply the layout, which invalidates any prior. The node
                // polls every 1 s of wall time while not ready, so wait 1.5 s of wall time.
                if (phaseTimer.hasElapsed(1.5 * speed)) {
                    long t = GtsamInterface.now();
                    gtsam.sendPrior(drivetrain.getSimPose(), t);
                    drivetrain.getOdomTwist(); // discard motion before the prior
                    next(Phase.RUN);
                    driveStart = Timer.getTimestamp() + 1.0;
                }
            }
            case RUN -> {
                long t = GtsamInterface.now();
                gtsam.sendOdom(drivetrain.getOdomTwist(), t);
                for (var f : frames) gtsam.sendFrame(f);
                gtsam.sendTruth(drivetrain.getSimPose(), drivetrain.getPose(), t);
                if (blackout != null) blackoutPub.set(isDarkAt(Timer.getTimestamp()), t);
                if (phaseTimer.hasElapsed(scenario.durationSeconds + 2.0)) finish();
            }
            case DONE -> {
                // Exiting while the clock thread is inside the HAL aborts the process
                if (clockThread == null || !clockThread.isAlive()) System.exit(exitCode);
            }
        }
        NetworkTableInstance.getDefault().flush();
    }

    @Override
    public void autonomousPeriodic() {
        // Hold still for the first second of RUN so the node can initialize, then drive
        if (phase == Phase.RUN && phaseTimer.hasElapsed(1.0)) {
            double tt = phaseTimer.get() - 1.0;
            if (tt < scenario.durationSeconds) {
                var v = scenario.velocity(tt);
                drivetrain.driveTrueFieldRelative(v[0], v[1], v[2]);
                return;
            }
        }
        drivetrain.driveTrueFieldRelative(0, 0, 0);
    }

    /** Blackout schedule: {@code visible} s of vision, then {@code dark} s without, repeating. */
    private record Blackout(double dark, double visible) {
        /** "DARK/VISIBLE" seconds, or null when unset. */
        static Blackout parse(String s) {
            if (s == null || s.isEmpty()) return null;
            var p = s.split("/");
            try {
                if (p.length == 2) {
                    var b = new Blackout(Double.parseDouble(p[0]), Double.parseDouble(p[1]));
                    if (b.dark > 0 && b.visible > 0 && Double.isFinite(b.dark + b.visible)) return b;
                }
            } catch (NumberFormatException e) {
                // fall through
            }
            throw new IllegalArgumentException("SIM_BLACKOUT=" + s + ": expected DARK/VISIBLE seconds, both > 0");
        }
    }

    /**
     * Whether a frame captured at {@code ts} (Timer.getTimestamp() seconds, the clock photon
     * stamps frames with) falls in a blackout. Cycles start at drive start with VISIBLE s of vision.
     */
    private boolean isDarkAt(double ts) {
        if (blackout == null || Double.isNaN(driveStart)) return false;
        double t = ts - driveStart;
        return t >= 0 && t % (blackout.dark + blackout.visible) >= blackout.visible;
    }

    private void next(Phase p) {
        phase = p;
        phaseTimer.restart();
    }

    /** End the run. Logs "done", which run_matrix.sh checks for. */
    private void finish() {
        phase = Phase.DONE;
        if (noise.outlier)
            DataLogManager.log("outliers: wrongId=" + noise.outlierWrongIds + " corner=" + noise.outlierCorners);
        if (noise.collision) DataLogManager.log("collisions: push=" + noise.pushes + " pin=" + noise.pins);
        DataLogManager.log("done");
        DataLogManager.stop();
        if (clockThread == null) System.exit(exitCode);
    }

    /** End the run with a non-zero exit code, without logging "done". */
    private void fail(String why) {
        phase = Phase.DONE;
        exitCode = 1;
        DataLogManager.log("FAILED: " + why);
        DataLogManager.stop();
        if (clockThread == null) System.exit(exitCode);
    }

    @Override
    public void simulationPeriodic() {
        // Vision first: VisionSystemSim stamps the pose it gets with the current time, so it must
        // get the pose for now, not the one after this step (that put frames 20 ms ahead).
        vision.simulationPeriodic(drivetrain.getSimPose());
        drivetrain.simulationPeriodic();
        RoboRioSim.setVInVoltage(
                Math.max(0.1, BatterySim.calculateDefaultBatteryLoadedVoltage(drivetrain.getCurrentDraw())));
    }
}
