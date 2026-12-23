package org.firstinspires.ftc.teamcode.autonomous;

import org.firstinspires.ftc.teamcode.FieldGeometry;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Robot;

import java.util.Arrays;
import java.util.function.Consumer;
import java.util.function.LongSupplier;
import java.util.function.DoubleSupplier;

/** Mechanism-only boundary. Movement tests stay NONE and never initialize hardware. */
public final class BioBuzzAutoMechanisms {
    public enum Kind { NONE, SHOOT, COLLECT }
    public static final class Action {
        public final Kind kind;
        public final int count; // Planned balls; strict shoot() verifies counts, shootFor() times a feed attempt.
        public final double timeoutSeconds;
        public final double durationSeconds; // Timed intake or shooting feed window; zero for counted shooting/path intake.
        /** Fixed flywheel RPM for this volley, or NaN for the distance table (AutoPath volleys 2/3 since 2026-12-06). */
        public final double rpm;
        private Action(Kind kind, int count, double timeoutSeconds, double durationSeconds) {
            this(kind,count,timeoutSeconds,durationSeconds,Double.NaN);
        }
        private Action(Kind kind, int count, double timeoutSeconds, double durationSeconds, double rpm) {
            if (kind != Kind.NONE && (!Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0)) {
                throw new IllegalArgumentException("Mechanism action needs a positive finite deadline");
            }
            if (kind == Kind.SHOOT && count < 1) throw new IllegalArgumentException("Shot count must be positive");
            if (!Double.isFinite(durationSeconds) || durationSeconds<0
                    || (kind==Kind.COLLECT && durationSeconds>=timeoutSeconds)) {
                throw new IllegalArgumentException("Intake duration must be finite and shorter than its timeout");
            }
            if (!Double.isNaN(rpm) && (kind!=Kind.SHOOT || !Double.isFinite(rpm) || rpm<=0)) {
                throw new IllegalArgumentException("A fixed RPM must be positive, for a shooting action");
            }
            this.kind=kind; this.count=count; this.timeoutSeconds=timeoutSeconds; this.durationSeconds=durationSeconds;
            this.rpm=rpm;
        }
        public static Action none() { return new Action(Kind.NONE,0,0,0); }
        public static Action shoot(int balls, double timeout) { return new Action(Kind.SHOOT,balls,timeout,0); }
        public static Action shootFor(int plannedBalls, double seconds, double spinupTimeout) {
            if (!Double.isFinite(seconds) || seconds<=0) throw new IllegalArgumentException("Shooting burst needs a positive finite duration");
            return new Action(Kind.SHOOT,plannedBalls,spinupTimeout,seconds);
        }
        /** Timed volley at a fixed flywheel RPM instead of the distance table. */
        public static Action shootFor(int plannedBalls, double seconds, double spinupTimeout, double rpm) {
            if (!Double.isFinite(seconds) || seconds<=0) throw new IllegalArgumentException("Shooting burst needs a positive finite duration");
            if (!Double.isFinite(rpm) || rpm<=0) throw new IllegalArgumentException("Fixed shot RPM must be positive and finite");
            return new Action(Kind.SHOOT,plannedBalls,spinupTimeout,seconds,rpm);
        }
        public static Action intakeDuringPath(double timeout) { return new Action(Kind.COLLECT,0,timeout,0); }
        public static Action intakeFor(double seconds, double timeout) {
            if (seconds<=0) throw new IllegalArgumentException("Stationary intake needs a positive duration");
            return new Action(Kind.COLLECT,0,timeout,seconds);
        }
    }

    /** Sampled sensors, not inferred completion based on elapsed feed time alone. */
    public static final class Observation {
        public final boolean ballPresent;
        public final int shotsFired;
        public final boolean sensorsReady;
        public Observation(boolean ballPresent, int shotsFired) {
            this(ballPresent,shotsFired,true);
        }
        public Observation(boolean ballPresent, int shotsFired, boolean sensorsReady) {
            this.ballPresent=ballPresent; this.shotsFired=shotsFired;
            this.sensorsReady=sensorsReady;
        }
    }
    public interface Hardware {
        default String diagnostics() { return "No controller diagnostics"; }
        /** True only once the gate has finished opening and both feed motors are running. */
        default boolean shootingBurstActive() { return false; }
        /**
         * Optional: the adapter has seen every planned ball leave and may end a timed burst before
         * its full window. The original adapter never does, so its timing is unchanged.
         */
        default boolean burstFinishedEarly(int plannedBalls) { return false; }
        Observation observe();
        void control(Kind request);
        void stopOutputs();
        /** Close the gate and stop intake/transmission; a ready flywheel may keep spinning. */
        default void stopFeed() { stopOutputs(); }
        /** Keep the flywheel at calibrated RPM while no feed is requested. */
        default void setShooterIdle(boolean spinning) { }
        /**
         * After the current shot, keep shooting for every request but SHOOT: gate open, intake +
         * transmission feeding. The flywheel holds the last volley's RPM, or
         * {@code rpm} when finite. {@code on=false} turns it off.
         */
        default void setContinuousFeed(boolean on, double rpm) { }
        /** Run the intake inward for the whole run, not only during collect commands. */
        default void setIntakeAlways(boolean running) { }
        /** Flywheel RPM for the active volley, or NaN to use the distance table. */
        default void setShotRpm(double rpm) { }
        void close();
    }

    private final Hardware hardware;
    private Kind request=Kind.NONE;
    private Observation observation;
    private boolean closed;
    private boolean commandActive;
    private boolean faultTolerant;
    private boolean shooterReady;
    private boolean intakeAlways;
    private LongSupplier activeClock;
    private long activeStart;
    private double activeTimeout;
    private double activeIntakeDuration;
    private double activeShotDuration;
    private int activeShotCount;
    private long burstStarted=-1;
    private boolean burstCompleted;
    private long shotLimit;
    private int skippedVolleys, ignoredSensorSamples;
    private String failure="";
    private String warning="";

    public BioBuzzAutoMechanisms() { this(null); }
    public BioBuzzAutoMechanisms(Hardware hardware) { this.hardware=hardware; }

    public static BioBuzzAutoMechanisms initialize(HardwareMap map, Robot.Alliance alliance) {
        RobotHardware hardware=new RobotHardware();
        try {
            hardware.robot.initMechanismsOnly(map, false);
            hardware.robot.alliance=alliance;
            if (hardware.robot.ballDistanceSensor == null) throw new IllegalStateException("Ball distance sensor required by the existing shooting/feeder interface");
            if (hardware.robot.colorSensor == null) throw new IllegalStateException("Color sensor required by Robot.updateSensors ball detection");
            if (!hardware.robot.gateCalibrated()) throw new IllegalStateException("Run Gate Calibration: saved gate endpoints are invalid");
            return new BioBuzzAutoMechanisms(hardware);
        } catch (RuntimeException error) {
            try { hardware.close(); } catch (RuntimeException cleanup) { error.addSuppressed(cleanup); }
            throw error;
        }
    }

    public static BioBuzzAutoMechanisms initialize(HardwareMap map, Robot.Alliance alliance,
                                                   DoubleSupplier headingCw, DoubleSupplier turnRateCw) {
        BioBuzzAutoMechanisms result=initialize(map,alliance);
        RobotHardware port=(RobotHardware)result.hardware;
        port.headingCw=headingCw; port.turnRateCw=turnRateCw;
        return result;
    }

    /** Also passes the Pedro position (inches) for odometry-based shot distance when tags are not visible. */
    public static BioBuzzAutoMechanisms initialize(HardwareMap map, Robot.Alliance alliance,
                                                   DoubleSupplier headingCw, DoubleSupplier turnRateCw,
                                                   DoubleSupplier xIn, DoubleSupplier yIn) {
        BioBuzzAutoMechanisms result=initialize(map,alliance,headingCw,turnRateCw);
        RobotHardware port=(RobotHardware)result.hardware;
        port.xIn=xIn; port.yIn=yIn;
        return result;
    }

    /**
     * Match autonomous policy: a bad feeder-sensor sample or a volley that cannot start is
     * reported in {@link #warning()} and the route keeps going. Without this, one I2C glitch or a
     * slow flywheel ended the whole autonomous. Diagnostic OpModes keep the strict default.
     */
    public void setFaultTolerant(boolean tolerant) { faultTolerant=tolerant; }

    /**
     * Keep the flywheel at the calibrated RPM between commands, as TeleOp does, so each volley
     * starts warm instead of spinning up from zero after the robot stops.
     */
    public void keepShooterReady(boolean ready) {
        if (closed) return;
        shooterReady=ready;
        if (hardware!=null) {
            hardware.setShooterIdle(ready);
            if (!ready && request==Kind.NONE) hardware.stopOutputs();
        }
    }

    /**
     * AutoPath: keep the intake ROLLER running inward from START to the end of the route. The
     * transmission runs only while collecting (and while feeding a volley), not between pickups.
     */
    public void keepIntakeRunning(boolean running) {
        if (closed) return;
        intakeAlways=running;
        if (hardware!=null) hardware.setIntakeAlways(running);
    }

    /**
     * AutoPath (2026-11-14): once the current volley's feed window ends, keep the whole shooting
     * sequence on (gate open, intake + transmission feeding) until cleanup, with
     * the flywheel holding that volley's RPM until {@link #continuousFeedRpm(double)} changes it.
     */
    public void continueFeedingAfterShot() {
        if (hardware!=null && !closed) hardware.setContinuousFeed(true,Double.NaN);
    }

    /** Continuous feeding at a fixed flywheel RPM instead of the distance table. */
    public void continuousFeedRpm(double rpm) {
        if (!Double.isFinite(rpm) || rpm<=0) throw new IllegalArgumentException("Continuous feed RPM must be positive");
        if (hardware!=null && !closed) hardware.setContinuousFeed(true,rpm);
    }

    /** Stationary operator-held test only; mutually exclusive with any command. */
    public void manualIntake(boolean running) {
        if (closed && !running) return; // An end callback may run after emergency shutdown.
        if (closed || commandActive || !failure.isEmpty()) throw new IllegalStateException("Mechanism port is unavailable or command-owned");
        request=running ? Kind.COLLECT : Kind.NONE;
        if (!running && hardware!=null) hardware.stopFeed();
    }

    /** Reads only. Safe to call in INIT; never runs a controller or commands a gate/motor. */
    public void observe() {
        if (hardware == null || closed) return;
        Observation sample=hardware.observe();
        if (valid(sample)) { observation=sample; return; }
        if (!faultTolerant) {
            observation=sample;
            throw new IllegalStateException("Mechanism sensor sample unavailable/nonfinite: " + hardware.diagnostics());
        }
        // Timed feeding/intake do not depend on this sample; treat the feeder as empty and continue.
        ignoredSensorSamples++;
        warning="Ignored " + ignoredSensorSamples + " invalid feeder sensor sample(s): " + hardware.diagnostics();
        observation=new Observation(false,sample!=null ? sample.shotsFired : 0,true);
    }

    /** Call exactly once per active FTC loop, after navigation and before Scheduler.execute(). */
    public void update() {
        if (closed) return;
        if (commandActive && activeShotDuration>0 && burstStarted>=0 && !burstCompleted
                && ((activeClock.getAsLong()-burstStarted)/1e9>=activeShotDuration
                || hardware.burstFinishedEarly(activeShotCount))) {
            burstCompleted=true;
            request=Kind.NONE;
            hardware.stopFeed(); // End feeding before another actuator write, even if no four sensor edges occurred.
        }
        if (commandActive && activeIntakeDuration>0 && (activeClock.getAsLong()-activeStart)/1e9>=activeIntakeDuration
                && request==Kind.COLLECT) {
            request=Kind.NONE;
            hardware.stopFeed(); // End timed intake before another actuator write.
        }
        if (commandActive && deadlineExpired(activeClock.getAsLong())) {
            if (faultTolerant && activeShotDuration>0) {
                skipVolley();
            } else {
                request=Kind.NONE;
                hardware.stopOutputs();
                throw new IllegalStateException(activeShotDuration>0
                        ? "Shooter did not begin feeding before RPM spin-up timeout: " + hardware.diagnostics()
                        : "Mechanism timeout before actuator output");
            }
        }
        observe();
        if (hardware != null && !closed && (request != Kind.NONE || shooterReady || intakeAlways)) {
            if (!validObservation()) throw new IllegalStateException("Mechanism sensor sample unavailable/nonfinite");
            if (request == Kind.SHOOT && activeShotDuration==0 && observation.shotsFired >= shotLimit) {
                // The fourth observed exit ends the burst before another feed motor write.
                request = Kind.NONE;
                hardware.stopFeed();
            } else {
                hardware.control(request);
                if (commandActive && request==Kind.SHOOT && activeShotDuration>0 && burstStarted<0
                        && hardware.shootingBurstActive()) {
                    burstStarted=activeClock.getAsLong();
                }
            }
        }
    }

    private void skipVolley() {
        String detail=hardware.diagnostics();
        burstCompleted=true;
        request=Kind.NONE;
        hardware.stopFeed();
        skippedVolleys++;
        warning=String.format(java.util.Locale.US,"Skipped volley %d: feeding never started within %.1f s; continuing route. %s",
                skippedVolleys,activeTimeout,detail);
    }

    private boolean deadlineExpired(long now) {
        // Timed shooting has a spin-up deadline, then its own complete feed window.
        if (activeShotDuration>0 && (burstStarted>=0 || burstCompleted)) return false;
        return (now-activeStart)/1e9>=activeTimeout;
    }

    private static boolean valid(Observation sample) {
        return sample != null && sample.sensorsReady;
    }

    private boolean validObservation() { return valid(observation); }

    public String intakePolicy() { return "Open-loop: path duration / configured FLOWER window; no stored-ball count"; }

    public Command command(Action action, LongSupplier clock, Consumer<String> onFailure) {
        final boolean[] active={false};
        final boolean[] previousBall={false};
        final int[] clearTransitions={0};
        final int[] baseline={0};
        final long[] began={0};
        final long[] stableSince={-1};
        return Command.build().requiring(this)
                .setStart(() -> {
                    if (hardware == null || closed || !validObservation()) {
                        failure="Mechanism hardware/sensors not initialized";
                        onFailure.accept(failure);
                        return;
                    }
                    if (commandActive) throw new IllegalStateException("Competing mechanism commands");
                    active[0]=true; commandActive=true;
                    began[0]=clock.getAsLong();
                    activeClock=clock; activeStart=began[0]; activeTimeout=action.timeoutSeconds;
                    activeIntakeDuration=action.kind==Kind.COLLECT ? action.durationSeconds : 0;
                    activeShotDuration=action.kind==Kind.SHOOT ? action.durationSeconds : 0;
                    activeShotCount=action.kind==Kind.SHOOT ? action.count : 0;
                    burstStarted=-1; burstCompleted=false;
                    stableSince[0]=-1;
                    clearTransitions[0]=0;
                    baseline[0]=observation.shotsFired;
                    shotLimit=(long) baseline[0]+action.count;
                    previousBall[0]=observation.ballPresent;
                    hardware.setShotRpm(action.kind==Kind.SHOOT ? action.rpm : Double.NaN);
                    request=action.kind;
                })
                .setDone(() -> {
                    if (!active[0] || closed || !failure.isEmpty()) return true;
                    long now=clock.getAsLong();
                    if (deadlineExpired(now)) {
                        if (faultTolerant && action.kind==Kind.SHOOT && action.durationSeconds>0) {
                            skipVolley();
                        } else {
                            failure="Mechanism timeout: " + action.kind;
                            onFailure.accept(failure);
                            return true;
                        }
                    }
                    if (!validObservation()) {
                        failure="Invalid mechanism sensor sample";
                        onFailure.accept(failure);
                        return true;
                    }
                    if (previousBall[0] && !observation.ballPresent) clearTransitions[0]++;
                    previousBall[0]=observation.ballPresent;
                    boolean done;
                    switch (action.kind) {
                        case SHOOT:
                            if (action.durationSeconds>0) {
                                done=burstCompleted; // Ball-clear count is advisory for timed continuous feeding.
                                break;
                            }
                            if (observation.shotsFired-baseline[0]>action.count) {
                                failure="Shot counter exceeded requested count";
                                onFailure.accept(failure);
                                return true;
                            }
                            if (observation.shotsFired-baseline[0]>=action.count && request==Kind.SHOOT) {
                                request=Kind.NONE;
                                hardware.stopFeed(); // End the burst at the requested ball count.
                            }
                            done=observation.shotsFired-baseline[0]>=action.count && clearTransitions[0]>=action.count;
                            break;
                        case COLLECT:
                            // This completes an intake attempt, never a measured inventory target.
                            return action.durationSeconds>0 && (now-began[0])/1e9>=action.durationSeconds;
                        default: done=true;
                    }
                    if (!done) { stableSince[0]=-1; return false; }
                    if (stableSince[0]<0) {
                        stableSince[0]=now;
                        request=Kind.NONE;
                        hardware.stopFeed(); // No extra feed/collection while verifying the result.
                    }
                    return (now-stableSince[0])/1e9>=BioBuzzAutoConfig.SETTLE_TIME_S;
                })
                .setEnd(reason -> {
                    if (!active[0]) return; // Ivy may end children which have never started.
                    request=Kind.NONE; commandActive=false;
                    try { hardware.setShotRpm(Double.NaN); hardware.stopFeed(); }
                    finally {
                        if (reason != EndCondition.NATURALLY && !closed) {
                            failure="Mechanism command interrupted: " + action.kind;
                            onFailure.accept(failure);
                        }
                    }
                });
    }

    public void stop() {
        closed=true;
        commandActive=false;
        shooterReady=false;
        intakeAlways=false;
        request=Kind.NONE;
        if (hardware != null) hardware.close();
    }
    public void setAlliance(Robot.Alliance alliance) {
        if (hardware instanceof RobotHardware) ((RobotHardware) hardware).robot.alliance = alliance;
    }
    /**
     * True when the latest sensor observation contains a fresh matching-alliance AprilTag.
     * Uses Robot.targetFresh rather than the briefly retained targetVisible state.
     * Call observe() or update() first; this accessor never reads hardware or commands outputs.
     */
    public boolean hasFreshAprilTag() {
        return !closed && hardware instanceof RobotHardware
                && ((RobotHardware) hardware).robot.targetFresh;
    }

    public String diagnostics() {
        String detail=hardware==null ? "inactive" : hardware.diagnostics();
        if (commandActive && activeShotDuration>0) {
            if (burstStarted<0 && !burstCompleted) {
                detail+=String.format(java.util.Locale.US,"; waiting %.2f s (force %.1f s, skip %.1f s)",
                        (activeClock.getAsLong()-activeStart)/1e9,
                        BioBuzzAutoConfig.SHOOT_FORCE_FEED_SECONDS,activeTimeout);
            } else if (burstStarted>=0) {
                detail+=String.format(java.util.Locale.US,"; timed feed %.2f/%.2f s (%s); exits advisory",
                        (activeClock.getAsLong()-burstStarted)/1e9,activeShotDuration,burstCompleted ? "complete" : "feeding");
            }
        }
        return detail;
    }
    public String feedRpmTelemetry() {
        if (!(hardware instanceof RobotHardware)) return "unavailable";
        RobotHardware port=(RobotHardware)hardware;
        return Double.isFinite(port.feedStartRpm) ? String.format(java.util.Locale.US,
                "%.0f / %.0f / %.0f RPM (%s)",port.feedStartRpm,port.feedTargetRpm,port.minBurstRpm,port.feedTrigger)
                : "waiting for stable speed";
    }
    public String state() {
        if (hardware == null) return "DISABLED - no mapped actions";
        if (closed) return "STOPPED";
        String mode=(shooterReady ? ", flywheel ready" : "") + (intakeAlways ? ", intake always on" : "");
        return mode.isEmpty() ? request.name() : request.name() + " (" + mode.substring(2) + ")";
    }
    /** CSV columns for {@link #logRow()}. */
    public static final String LOG_HEADER="request,shot_phase,gate_open,target_fresh,target_visible,target_id,tx_deg,"
            + "dist_m,frame_age_ms,shots_fired,"
            + "shooter_rpm,shooter_target_rpm,shooter_mode,shooter_power,"
            + "intake_power,intake_vel_tps,transmission_power,transmission_vel_tps,ball_present,feed_trigger,"
            + "rpm_slope,feed_wait,tags";

    /** One CSV row of vision/shot state for AutoPath's run log (empty without real hardware). */
    public String logRow() {
        String head=request.name();
        if (!(hardware instanceof RobotHardware)) return head;
        return head+","+((RobotHardware)hardware).logRow();
    }

    public String failure() { return failure; }
    /** Non-fatal problems the fault-tolerant route continued through. Empty when none. */
    public String warning() { return warning; }

    /** Reuses existing Robot controllers. This adapter never calls Robot.drive(), init() or stop(). */
    static final class RobotHardware implements Hardware {
        private enum Phase { IDLE, SPINUP, GATE_OPENING, FEEDING }
        /**
         * The one inward direction (TeleOp gamepad 1 RIGHT trigger) for BOTH collecting and
         * feeding shots: intake -1, transmission -1. Only the gate differs (closed = collect and
         * stack balls against it, open = shoot). Collecting must never run the opposite way.
         */
        static final double INWARD_INTAKE_POWER = -Robot.INTAKE_POWER;
        static final double INWARD_TRANSMISSION_POWER = -Robot.TRANSMISSION_INDEX_POWER;

        final Robot robot;
        private final LongSupplier clock;
        DoubleSupplier headingCw, turnRateCw;
        /** Pedro position in inches; used for odometry-based shot distance when tags are not visible. */
        DoubleSupplier xIn, yIn;
        /** Last feed powers this adapter commanded (logged; reading them back costs a hub transaction). */
        private double loggedIntakePower, loggedTransmissionPower;
        /** The feed is holding the next ball for the flywheel (logged). */
        private boolean feedWaiting;
        private Phase phase=Phase.IDLE;
        private boolean idleSpin;
        private boolean continuousFeed; // Keep feeding between/after shots.
        private double continuousFeedRpm=Double.NaN; // NaN: hold the last volley's RPM.
        private double lastVolleyRpm=Double.NaN;
        private boolean continuousActive;
        private double lastRawX=Double.NaN, lastRawY=Double.NaN;
        private long lastRawAt=-1;
        private double rawSpeedInS=Double.NaN;
        private boolean aimFarCell, aimCellChosen;
        private boolean intakeAlways;
        private boolean gateCommandOpen;
        private long gateMovedAt=-1;
        private boolean previousBurstBall;
        private long gateOpenedAt=-1;
        private double burstBaseRpm=Double.NaN;
        private long shootingBegan=-1, speedStableSince=-1, lastSpeedSample=-1;
        private double stableTargetRpm=Double.NaN;
        private int stableSpeedSamples;
        private double feedStartRpm=Double.NaN, feedTargetRpm=Double.NaN, minBurstRpm=Double.NaN;
        private String feedTrigger="";
        private final double[] distanceSamples=new double[Math.max(1,BioBuzzAutoConfig.DISTANCE_FILTER_SAMPLES)];
        private int distanceCount, distanceNext;
        private long lastDistanceAt=-1;
        private String detail="Not sampled";
        private boolean used;

        RobotHardware() { this(new Robot()); }
        RobotHardware(Robot robot) { this(robot,System::nanoTime); }
        RobotHardware(Robot robot, LongSupplier clock) { this.robot=robot; this.clock=clock; }

        @Override public String diagnostics() {
            double stableSeconds=speedStableSince<0 ? 0 : (clock.getAsLong()-speedStableSince)/1e9;
            String readiness=String.format(java.util.Locale.US,"; %s; speed stable %.2f/%.2f s (%d samples, +/-%.0f RPM)",
                    phase,stableSeconds,BioBuzzAutoConfig.SHOOT_READY_STABLE_SECONDS,stableSpeedSamples,
                    BioBuzzAutoConfig.SHOOT_READY_RPM_TOLERANCE);
            String burst=Double.isFinite(feedStartRpm) ? String.format(java.util.Locale.US,
                    "; feed-start RPM %.0f/%.0f (%s); min burst RPM %.0f",
                    feedStartRpm,feedTargetRpm,feedTrigger,minBurstRpm) : "";
            return detail+readiness+burst;
        }
        @Override public boolean shootingBurstActive() { return phase==Phase.FEEDING; }

        private static double motorVelocity(com.qualcomm.robotcore.hardware.DcMotorEx motor) {
            // Served from the hub's bulk cache (AUTO mode), so this adds no hardware transaction.
            try { return motor==null ? Double.NaN : motor.getVelocity(); } catch (RuntimeException e) { return Double.NaN; }
        }

        String logRow() {
            String tags=robot.visionTagDetails();
            return String.format(java.util.Locale.US,
                    "%s,%d,%d,%d,%d,%.2f,%.3f,%.0f,%d,"
                            + "%.0f,%.0f,%s,%.2f,"
                            + "%.2f,%.0f,%.2f,%.0f,%d,%s,%.0f,%d,\"%s\"",
                    continuousActive ? "CONTINUOUS" : phase.toString(),robot.gateOpen ? 1 : 0,
                    robot.targetFresh ? 1 : 0,robot.targetVisible ? 1 : 0,robot.targetId,robot.targetTx,
                    robot.targetDistanceMeters,robot.targetFrameAgeMs(),robot.shotsFired,
                    robot.shooterRpm(),robot.targetRpm+robot.rpmTrim,
                    !robot.shooterOn ? "OFF" : robot.shooterFeedBoost ? "BOOST" : robot.flywheel.stalled || robot.shooter2DirectionFault ? "FAULT" : "HOLD",
                    robot.shooterCommandedPower,
                    loggedIntakePower,motorVelocity(robot.intake),
                    loggedTransmissionPower,motorVelocity(robot.transmission),
                    robot.ballPresent ? 1 : 0,feedTrigger.isEmpty() ? "-" : feedTrigger.replace(',',';'),
                    robot.shooterRpmSlope,feedWaiting ? 1 : 0,
                    tags==null ? "" : tags.replace('"','\''));
        }
        @Override public void setShooterIdle(boolean spinning) { idleSpin=spinning; }
        /** Fixed RPM of the active volley (NaN: distance table). */
        private double fixedShotRpm=Double.NaN;
        @Override public void setShotRpm(double rpm) { fixedShotRpm=rpm; }
        @Override public void setContinuousFeed(boolean on, double rpm) {
            continuousFeed=on; continuousFeedRpm=on ? rpm : Double.NaN;
        }
        @Override public void setIntakeAlways(boolean running) { intakeAlways=running; }

        @Override public Observation observe() {
            robot.updateSensors();
            // Count actual feeder presence->clear transitions during the open burst, not
            // timed gate pulses. Observe before control so the fourth exit stops immediately.
            if (phase==Phase.FEEDING) {
                if (previousBurstBall && !robot.ballPresent) robot.shotsFired++;
                previousBurstBall=robot.ballPresent;
            }
            detail=String.format(java.util.Locale.US,"RPM %.0f/%.0f; target fresh=%s tx=%.2f distance=%.3f m (filtered %.3f m); gate calibrated=%s; ball=%s distance=%.2f cm; exits=%d",
                    robot.shooterRpm(),robot.targetRpm+robot.rpmTrim,robot.targetFresh,
                    robot.targetTx,robot.targetDistanceMeters,filteredDistance(clock.getAsLong()),robot.gateCalibrated(),
                    robot.ballPresent,robot.ballDistanceCm,robot.shotsFired);
            if (hasPose()) {
                detail+=String.format(java.util.Locale.US,"; target %s CELL (%.1f, %.1f)",
                        aimFarCell ? "far" : "START-side",FieldGeometry.hiveXIn(),FieldGeometry.cellYIn(aimFarCell));
            }
            return new Observation(robot.ballPresent,robot.shotsFired,
                    Double.isFinite(robot.ballDistanceCm) && robot.ballDistanceCm > 0);
        }

        boolean hasPose() { return xIn!=null && yIn!=null && headingCw!=null; }

        /** Updates target CELL choice and chassis speed from Pedro pose. */
        private void updatePoseState(long now) {
            double x=xIn.getAsDouble(), y=yIn.getAsDouble();
            if (lastRawAt>=0 && now>lastRawAt && Double.isFinite(lastRawX) && Double.isFinite(x) && Double.isFinite(y)) {
                rawSpeedInS=Math.hypot(x-lastRawX,y-lastRawY)/((now-lastRawAt)/1e9);
            }
            lastRawX=x; lastRawY=y; lastRawAt=now;
            if (Double.isFinite(y)) {
                aimFarCell=FieldGeometry.aimFarCell(y,aimFarCell,aimCellChosen);
                aimCellChosen=true;
            }
        }

        /** Floor range (in) from the shooter position to the aimed CELL, or NaN. */
        private double odometryRangeIn() {
            if (!hasPose()) return Double.NaN;
            return FieldGeometry.rangeToCellIn(xIn.getAsDouble(),yIn.getAsDouble(),
                    -Math.toRadians(headingCw.getAsDouble()),aimFarCell);
        }

        /** Shot distance (m) from the odometry range to the aimed CELL, or NaN. */
        private double odometryShotDistanceM() {
            return FieldGeometry.shotDistanceM(odometryRangeIn());
        }

        @Override public void control(Kind request) {
            used=true;
            long now=clock.getAsLong();
            if (BioBuzzAutoConfig.SHOOTER_VOLTAGE_COMPENSATION) robot.compensateShooterForVoltage(now);
            boolean shooting=request==Kind.SHOOT;
            boolean continuous=continuousFeed && !shooting;
            continuousActive=continuous;
            boolean spin=shooting || idleSpin || continuous;
            boolean odometry=hasPose();
            if (odometry) updatePoseState(now);

            // Same measured distance table and tuned flywheel controller as TeleOp, from a median-filtered distance.
            boolean validDistance;
            if (odometry) {
                // Tags in view: the Limelight distance, the measure the RPM table was recorded with.
                // Otherwise the odometry range converted to that measure (learned tag height).
                boolean camera=robot.targetFresh && Double.isFinite(robot.targetDistanceMeters) && robot.targetDistanceMeters>0;
                double d=camera ? robot.targetDistanceMeters : odometryShotDistanceM();
                if (camera && Double.isFinite(rawSpeedInS) && rawSpeedInS<6) FieldGeometry.learnShotHeight(d,odometryRangeIn());
                validDistance=Double.isFinite(d) && d>0;
                if (validDistance) recordDistance(d,now);
            } else {
                validDistance=robot.targetFresh && Double.isFinite(robot.targetDistanceMeters)
                        && robot.targetDistanceMeters>0;
                if (validDistance) recordDistance(robot.targetDistanceMeters,now);
            }
            boolean latched=(phase==Phase.GATE_OPENING || phase==Phase.FEEDING) && Double.isFinite(burstBaseRpm);
            // A volley with a fixed RPM (AutoPath volleys 2 and 3) uses it in place of the distance table.
            double distanceRpm=Double.isFinite(fixedShotRpm) ? fixedShotRpm : Robot.rpmForDistance(filteredDistance(now));
            double baseRpm=continuous
                    ? (Double.isFinite(continuousFeedRpm) ? continuousFeedRpm
                    : Double.isFinite(lastVolleyRpm) ? lastVolleyRpm : distanceRpm)
                    : latched ? burstBaseRpm : distanceRpm;
            robot.shooterOn=spin;
            robot.updateShooter(baseRpm);
            double measuredRpm=robot.shooterRpm();
            double targetRpm=robot.targetRpm+robot.rpmTrim;

            if (shooting) {
                if (phase==Phase.IDLE) {
                    phase=Phase.SPINUP;
                    shootingBegan=now;
                    resetSpeedQualification();
                    feedStartRpm=feedTargetRpm=minBurstRpm=Double.NaN;
                    feedTrigger="";
                }
                if (phase==Phase.SPINUP) {
                    double waited=(now-shootingBegan)/1e9;
                    // A single target crossing during acceleration is not a settled flywheel.
                    boolean stable=speedQualified(now,robot.gateCalibrated(),measuredRpm,targetRpm);
                    boolean forced=!stable && robot.gateCalibrated()
                            && waited>=BioBuzzAutoConfig.SHOOT_FORCE_FEED_SECONDS
                            && Double.isFinite(measuredRpm) && Double.isFinite(targetRpm) && targetRpm>0
                            && measuredRpm>=BioBuzzAutoConfig.SHOOT_FORCE_MIN_RPM_FRACTION*targetRpm;
                    if (stable || forced) {
                        // Stationary burst: do not chase noisy distance frames while feeding.
                        phase=Phase.GATE_OPENING;
                        gateOpenedAt=now;
                        burstBaseRpm=baseRpm;
                        lastVolleyRpm=baseRpm; // Continuous feeding holds this until told otherwise.
                        feedTrigger=forced ? String.format(java.util.Locale.US,"forced at %.1f s",waited)
                                : "at speed";
                        feedStartRpm=measuredRpm; feedTargetRpm=targetRpm; minBurstRpm=measuredRpm;
                    }
                }
                // Wait for the gate to physically open before pushing balls into it.
                // ...and, with the intake always on, until the reversal off the gate has finished.
                if (phase==Phase.GATE_OPENING
                        && (now-gateOpenedAt)/1e9>=Math.max(BioBuzzAutoConfig.GATE_OPEN_WAIT_SECONDS,
                        intakeAlways ? BioBuzzAutoConfig.GATE_RELIEF_SECONDS : 0)) {
                    phase=Phase.FEEDING;
                    previousBurstBall=robot.ballPresent;
                }
                if (phase!=Phase.SPINUP && Double.isFinite(measuredRpm)) {
                    minBurstRpm=Double.isFinite(minBurstRpm) ? Math.min(minBurstRpm,measuredRpm) : measuredRpm;
                }
                // Gate CLOSED while spinning up, OPEN while it travels, then both RT-direction motors.
                // With the intake always on, the roller keeps running, but the transmission stops
                // packing balls into the closed gate, then briefly backs them off while it opens.
                boolean feeding=phase==Phase.FEEDING;
                boolean relieving=intakeAlways && phase==Phase.GATE_OPENING
                        && (now-gateOpenedAt)/1e9<BioBuzzAutoConfig.GATE_RELIEF_SECONDS;
                driveFeeder(now,phase!=Phase.SPINUP,
                        feeding || intakeAlways ? INWARD_INTAKE_POWER : 0,
                        feeding ? INWARD_TRANSMISSION_POWER
                                : relieving ? -Math.signum(INWARD_TRANSMISSION_POWER)*BioBuzzAutoConfig.GATE_RELIEF_TRANSMISSION_POWER : 0);
            } else if (continuous) {
                // Shooting sequence stays on: gate open, both feed motors inward, fixed RPM.
                resetShot();
                driveFeeder(now,true,INWARD_INTAKE_POWER,INWARD_TRANSMISSION_POWER);
            } else {
                resetShot();
                // Collect in the same direction as the shot, gate closed: balls stack against the gate.
                // The always-on intake keeps only the roller running between pickups; the
                // transmission runs only while actually collecting (user request 2026-11-13).
                boolean collecting=request==Kind.COLLECT;
                boolean roller=collecting || (intakeAlways && request==Kind.NONE);
                double intake=roller ? INWARD_INTAKE_POWER : 0;
                double transmission=collecting ? INWARD_TRANSMISSION_POWER : 0;
                if (collecting && BioBuzzAutoConfig.COLLECT_AT_TELEOP_POWERS) {
                    // Same collecting powers as TeleOp V2, ball-seen powers once the sensor sees a ball.
                    intake=Robot.collectingPower(intake,Robot.INTAKE_COLLECT_POWER,
                            Robot.INTAKE_BALL_SEEN_POWER,robot.ballPresent);
                    transmission=Robot.collectingPower(transmission,Robot.TRANSMISSION_COLLECT_POWER,
                            Robot.TRANSMISSION_BALL_SEEN_POWER,robot.ballPresent);
                }
                driveFeeder(now,false,intake,transmission);
            }
            robot.updateLed();
        }

        /** Calibrated gate plus both feed motors; the transmission never pushes balls into a moving gate. */
        private void driveFeeder(long now, boolean open, double intakePower, double transmissionPower) {
            boolean calibrated=robot.gateCalibrated();
            open&=calibrated;
            if (open!=gateCommandOpen) { gateCommandOpen=open; gateMovedAt=now; }
            boolean gateMoving=gateMovedAt>=0 && (now-gateMovedAt)/1e9<BioBuzzAutoConfig.GATE_OPEN_WAIT_SECONDS;
            robot.gateOpen=open;
            if (calibrated) robot.gateController.commandSaved(open);
            robot.intake.setPower(intakePower);
            loggedIntakePower=intakePower;
            // While the gate moves, never push balls INTO it; backing them off is allowed.
            boolean intoGate=transmissionPower!=0 && Math.signum(transmissionPower)==Math.signum(INWARD_TRANSMISSION_POWER);
            loggedTransmissionPower=calibrated && !(gateMoving && intoGate) ? transmissionPower : 0;
            // Shooting: feed at the slower constant power so balls are spaced and the flywheel recovers.
            // ...and (same as TeleOp V2) hold the next ball while the flywheel recovers or overshoots.
            boolean pushing=open && intoGate && loggedTransmissionPower!=0;
            feedWaiting=pushing && BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL && robot.feedShouldWait();
            loggedTransmissionPower=feedWaiting ? 0
                    : Robot.shootingFeedTransmission(loggedTransmissionPower,open && intoGate);
            robot.transmission.setPower(loggedTransmissionPower);
        }

        private void closeGate(RuntimeException[] first) {
            if (gateCommandOpen) gateMovedAt=clock.getAsLong();
            gateCommandOpen=false;
            robot.gateOpen=false;
            // Robot init already closed the gate; this re-closes it after use.
            attempt(() -> { if (used && robot.gateController!=null) robot.gateController.commandSaved(false); },first);
        }

        private void recordDistance(double meters, long now) {
            distanceSamples[distanceNext]=meters;
            distanceNext=(distanceNext+1)%distanceSamples.length;
            distanceCount=Math.min(distanceCount+1,distanceSamples.length);
            lastDistanceAt=now;
        }

        /** Median of recent fresh tag distances, or NaN (table default RPM) when none is recent. */
        private double filteredDistance(long now) {
            if (distanceCount==0 || lastDistanceAt<0
                    || (now-lastDistanceAt)/1e9>BioBuzzAutoConfig.DISTANCE_HOLD_SECONDS) return Double.NaN;
            double[] sorted=Arrays.copyOf(distanceSamples,distanceCount);
            Arrays.sort(sorted);
            int middle=distanceCount/2;
            return distanceCount%2==1 ? sorted[middle] : (sorted[middle-1]+sorted[middle])/2;
        }

        private boolean speedQualified(long now, boolean targetOk, double measuredRpm, double targetRpm) {
            if (!targetOk || !Double.isFinite(measuredRpm) || !Double.isFinite(targetRpm)
                    || measuredRpm<=0 || targetRpm<=0
                    || Math.abs(measuredRpm-targetRpm)>BioBuzzAutoConfig.SHOOT_READY_RPM_TOLERANCE) {
                resetSpeedQualification();
                return false;
            }
            if (speedStableSince<0
                    || (lastSpeedSample>=0 && (now-lastSpeedSample)/1e9>BioBuzzAutoConfig.SHOOT_READY_MAX_SAMPLE_GAP_SECONDS)
                    || Math.abs(targetRpm-stableTargetRpm)>BioBuzzAutoConfig.SHOOT_READY_TARGET_CHANGE_RPM) {
                speedStableSince=now; stableTargetRpm=targetRpm; stableSpeedSamples=0;
            }
            if (lastSpeedSample!=now || stableSpeedSamples==0) stableSpeedSamples++;
            lastSpeedSample=now;
            return shootingBegan>=0 && (now-shootingBegan)/1e9>=BioBuzzAutoConfig.SHOOT_MIN_SPINUP_SECONDS
                    && (now-speedStableSince)/1e9>=BioBuzzAutoConfig.SHOOT_READY_STABLE_SECONDS
                    && stableSpeedSamples>=BioBuzzAutoConfig.SHOOT_READY_MIN_SAMPLES;
        }

        private void resetSpeedQualification() {
            speedStableSince=lastSpeedSample=-1;
            stableTargetRpm=Double.NaN; stableSpeedSamples=0;
        }

        private void resetShot() {
            phase=Phase.IDLE;
            previousBurstBall=false;
            gateOpenedAt=-1; shootingBegan=-1;
            burstBaseRpm=Double.NaN;
            resetSpeedQualification();
        }

        @Override public void stopFeed() {
            // A volley handing over to continuous feeding keeps the gate open and both motors running.
            if (continuousFeed) { resetShot(); return; }
            if (!idleSpin && !intakeAlways) { stopOutputs(); return; }
            resetShot();
            RuntimeException[] first={null};
            if (!idleSpin) {
                robot.shooterOn=false;
                attempt(robot::stopShooterMotors,first); // Both flywheel motors.
            }
            // An always-on intake keeps spinning; the transmission waits for the gate to close.
            loggedIntakePower=intakeAlways ? INWARD_INTAKE_POWER : 0; loggedTransmissionPower=0; feedWaiting=false;
            attempt(() -> { if (robot.intake!=null) robot.intake.setPower(intakeAlways ? INWARD_INTAKE_POWER : 0); },first);
            attempt(() -> { if (robot.transmission!=null) robot.transmission.setPower(0); },first);
            closeGate(first);
            if (first[0]!=null) throw first[0];
        }

        @Override public void stopOutputs() {
            continuousFeed=false; continuousFeedRpm=Double.NaN; continuousActive=false;
            robot.shooterOn=false;
            resetShot();
            distanceCount=distanceNext=0; lastDistanceAt=-1;
            RuntimeException[] first={null};
            attempt(robot::stopShooterMotors,first); // Both flywheel motors.
            loggedIntakePower=0; loggedTransmissionPower=0; feedWaiting=false;
            attempt(() -> { if (robot.intake!=null) robot.intake.setPower(0); },first);
            attempt(() -> { if (robot.transmission!=null) robot.transmission.setPower(0); },first);
            closeGate(first);
            if (first[0]!=null) throw first[0];
        }
        @Override public void close() {
            idleSpin=false; intakeAlways=false;
            try { stopOutputs(); }
            finally { if (robot.Limelight!=null) robot.Limelight.stop(); }
        }
        private static void attempt(Runnable action, RuntimeException[] first) {
            try { action.run(); }
            catch (RuntimeException error) { if (first[0]==null) first[0]=error; else first[0].addSuppressed(error); }
        }
    }
}
