package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import android.content.SharedPreferences;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.FieldGeometry;
import org.firstinspires.ftc.teamcode.Robot;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** SDK HardwareMap override and recording real SDK interfaces; no stubbed Pedro/Ivy API. */
public final class MechanismIsolationRegression {
    static int checks;
    static void check(boolean ok,String message) { checks++; if (!ok) throw new AssertionError(message); }
    static final class Motor implements InvocationHandler {
        final List<String> trace=new ArrayList<>();
        boolean failStop;
        double power=1;
        double velocity, commandedVelocity;
        final DcMotorEx device=(DcMotorEx)Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),new Class<?>[]{DcMotorEx.class},this);
        @Override public Object invoke(Object proxy,Method method,Object[] args) {
            String name=method.getName();
            if (name.equals("setPower")) {
                trace.add(name+":"+args[0]);
                if (failStop) throw new IllegalStateException("simulated write failure");
                power=(double)args[0]; return null;
            }
            if (name.equals("getVelocity")) return velocity;
            if (name.equals("getCurrentPosition")) return 0;
            if (name.equals("setVelocity")) { commandedVelocity=(double)args[0]; trace.add(name+":"+args[0]); return null; }
            if (name.equals("setDirection") || name.equals("setZeroPowerBehavior") || name.equals("setMode")) {
                trace.add(name+":"+args[0]); return null;
            }
            if (name.equals("setVelocityPIDFCoefficients")) {
                trace.add(name+":"+java.util.Arrays.toString(args)); return null;
            }
            throw new AssertionError("Unexpected motor call " + name);
        }
    }
    static final class MapFixture extends HardwareMap {
        final Map<String,Motor> motors=new HashMap<>();
        final List<String> lookups=new ArrayList<>();
        int servoWrites;
        final List<Double> gatePositions=new ArrayList<>();
        final Servo gate=(Servo)Proxy.newProxyInstance(Servo.class.getClassLoader(),new Class<?>[]{Servo.class},(proxy,method,args)-> {
            if (method.getName().equals("setPosition")) { servoWrites++; gatePositions.add((double)args[0]); return null; }
            throw new AssertionError("Unexpected servo call " + method.getName());
        });
        /** Robot init closes the gate once; check it, then forget it so later counts see only what follows. */
        void expectInitClosed() {
            check(gatePositions.equals(java.util.Collections.singletonList(Robot.GATE_CLOSED)),"INIT commands the gate CLOSED");
            gatePositions.clear(); servoWrites=0;
        }
        MapFixture() {
            super(null,null);
            for (String name:new String[]{"intake","transmission","shooter","frontleft","frontright","backleft","backright"}) motors.put(name,new Motor());
        }
        @Override public <T> T get(Class<? extends T> type,String name) {
            lookups.add(name);
            if (name.equals("torqueservo1")) return type.cast(gate);
            if (motors.containsKey(name)) return type.cast(motors.get(name).device);
            throw new AssertionError("Unexpected required device " + name);
        }
        @Override public <T> T tryGet(Class<? extends T> type,String name) { lookups.add(name); return null; }
        @Override public <T> List<T> getAll(Class<? extends T> type) { return Collections.emptyList(); }
    }
    static final SharedPreferences PREFS=(SharedPreferences)Proxy.newProxyInstance(
            SharedPreferences.class.getClassLoader(),new Class<?>[]{SharedPreferences.class},(proxy,method,args)-> {
                if (method.getName().equals("contains")) return false;
                if (method.getName().equals("getFloat") || method.getName().equals("getBoolean")) return args[1];
                throw new AssertionError("Unexpected preferences call "+method.getName());
            });
    static class TestRobot extends Robot {
        @Override protected SharedPreferences gatePreferences(HardwareMap map) { return PREFS; }
    }
    public static void main(String[] args) throws Exception {
        MapFixture only=new MapFixture(); Robot mechanisms=new TestRobot(); mechanisms.initMechanismsOnly(only,false);
        for (String name:new String[]{"frontleft","frontright","backleft","backright","turret"}) {
            check(!only.lookups.contains(name),"Mechanism init cannot touch " + name);
        }
        only.expectInitClosed();
        MapFixture whole=new MapFixture(); Robot robot=new TestRobot(); robot.init(whole,false);
        check(!whole.lookups.contains("turret"),"Whole Robot init never looks up removed turret motor");
        for (String name:new String[]{"intake","transmission","shooter"}) {
            check(only.motors.get(name).trace.equals(whole.motors.get(name).trace),"TeleOp and Auto retain identical initialization for " + name);
        }
        // TeleOp (Robot.drive) and Autonomous (Pedro, Constants.java) must turn every wheel the same way. Robot.drive
        // negates its left powers and Pedro does not, so their direction settings differ on the left (2026-12-22).
        robot.drive(0.5,0,0);
        com.qualcomm.robotcore.hardware.DcMotorSimple.Direction[] pedro={
                org.firstinspires.ftc.teamcode.Constants.drivetrainConfig.frontLeftDirection.get(),
                org.firstinspires.ftc.teamcode.Constants.drivetrainConfig.frontRightDirection.get(),
                org.firstinspires.ftc.teamcode.Constants.drivetrainConfig.backLeftDirection.get(),
                org.firstinspires.ftc.teamcode.Constants.drivetrainConfig.backRightDirection.get()};
        String[] wheels={"frontleft","frontright","backleft","backright"};
        for (int i=0;i<wheels.length;i++) {
            boolean teleOpBackward=whole.motors.get(wheels[i]).trace.toString().contains("REVERSE")
                    ^ whole.motors.get(wheels[i]).power<0;
            check(teleOpBackward==(pedro[i]==com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE),
                    "Driving forward, TeleOp and Autonomous turn "+wheels[i]+" the same way");
        }
        check(whole.motors.get("intake").trace.toString().contains("REVERSE")
                        && !whole.motors.get("intake").trace.toString().contains("FORWARD"),
                "Intake direction is REVERSE for every OpMode (reversed 2026-11-23): "+whole.motors.get("intake").trace);
        check(whole.motors.get("transmission").trace.toString().contains("FORWARD")
                        && !whole.motors.get("transmission").trace.toString().contains("REVERSE"),
                "Transmission direction is FORWARD for every OpMode (reversed 2026-11-23): "+whole.motors.get("transmission").trace);
        check(only.motors.get("intake").trace.toString().contains("REVERSE")
                        && only.motors.get("transmission").trace.toString().contains("FORWARD"),
                "AutoPath's mechanism-only init uses the same reversed feed directions");
        check(whole.motors.get("shooter").trace.toString().contains("REVERSE")
                        && !whole.motors.get("shooter").trace.toString().contains("FORWARD")
                        && only.motors.get("shooter").trace.toString().contains("REVERSE"),
                "Shooter direction is REVERSE for every OpMode (reversed 2026-11-23): "+whole.motors.get("shooter").trace);
        BioBuzzAutoMechanisms.RobotHardware adapter=new BioBuzzAutoMechanisms.RobotHardware(new TestRobot());
        adapter.robot.intake=only.motors.get("intake").device;
        adapter.robot.transmission=only.motors.get("transmission").device;
        adapter.robot.shooter=only.motors.get("shooter").device;
        adapter.robot.gate=only.gate;
        only.motors.get("shooter").failStop=true;
        try { adapter.close(); throw new AssertionError("Simulated cleanup error should surface"); }
        catch (IllegalStateException expected) {
            for (String name:new String[]{"intake","transmission"}) {
                check(only.motors.get(name).power==0,"Cleanup failure cannot skip stopping " + name);
            }
        }
        check(only.servoWrites==0,"Unused mechanisms add no cleanup gate command after the INIT close");
        MapFixture intakeMap=new MapFixture();
        BioBuzzAutoMechanisms.RobotHardware intakePort=new BioBuzzAutoMechanisms.RobotHardware(new TestRobot());
        intakePort.robot.initMechanismsOnly(intakeMap,false); intakeMap.expectInitClosed();
        intakePort.control(BioBuzzAutoMechanisms.Kind.COLLECT);
        check(intakeMap.motors.get("intake").power==-Robot.INTAKE_COLLECT_POWER
                        && intakeMap.motors.get("transmission").power==-Robot.TRANSMISSION_COLLECT_POWER,
                "Collecting runs intake AND transmission in the shooting-feed (gamepad 1 RT) direction, at TeleOp V2's collect powers: "
                        +intakeMap.motors.get("intake").power+"/"+intakeMap.motors.get("transmission").power);
        check(Robot.INTAKE_COLLECT_POWER==1.0 && Robot.TRANSMISSION_COLLECT_POWER==0.7
                        && Robot.INTAKE_BALL_SEEN_POWER==1.0 && Robot.TRANSMISSION_BALL_SEEN_POWER==0.5,
                "Collect powers: intake 1.0 / transmission 0.7, ball seen 1.0 / 0.5");
        check(intakeMap.motors.get("shooter").power==0,"Collection cannot run shooter");
        intakePort.robot.ballPresent=true;
        intakePort.control(BioBuzzAutoMechanisms.Kind.COLLECT);
        check(intakeMap.motors.get("intake").power==-Robot.INTAKE_BALL_SEEN_POWER
                        && intakeMap.motors.get("transmission").power==-Robot.TRANSMISSION_BALL_SEEN_POWER,
                "A ball at the feeder sensor does not stop collection (ball-seen powers); the closed gate holds the stack: "
                        +intakeMap.motors.get("intake").power+"/"+intakeMap.motors.get("transmission").power);
        BioBuzzAutoConfig.COLLECT_AT_TELEOP_POWERS=false;
        try {
            intakePort.control(BioBuzzAutoMechanisms.Kind.COLLECT);
            check(intakeMap.motors.get("intake").power==-Robot.INTAKE_POWER
                            && intakeMap.motors.get("transmission").power==-Robot.TRANSMISSION_INDEX_POWER,
                    "COLLECT_AT_TELEOP_POWERS=false: collecting at full power as before");
        } finally { BioBuzzAutoConfig.COLLECT_AT_TELEOP_POWERS=true; }
        check(!intakeMap.lookups.contains("flower"),"Autonomous mechanisms never map the flower lever");
        check(intakePort.robot.gateController.command==Robot.GATE_CLOSED,"Collection uses main's calibrated gate controller");
        intakePort.robot.gateController.closedPosition=.67;
        intakePort.close();
        check(intakePort.robot.gateController.command==.67,"Stop honors saved closed endpoint, not a hardcoded default");
        for (String name:new String[]{"intake","transmission","shooter"}) {
            check(intakeMap.motors.get(name).power==0,"Completion stops "+name);
        }
        continuousVolley();
        timedContinuousVolley();
        calibratedRpm();
        stableSpeedBeforeFeeding();
        forcedFeed();
        readyShooterBetweenCommands();
        continuousFeedAfterVolley();
        alwaysOnIntake();
        odometryShotQualifies();
        autoFeedWaitsForFlywheel();
        System.out.println("Passed " + checks + " mechanism initialization/isolation/cleanup checks.");
    }

    static final long STEP_NS=20_000_000L;
    static final long GATE_WAIT_NS=Math.round(BioBuzzAutoConfig.GATE_OPEN_WAIT_SECONDS*1e9);

    static BioBuzzAutoMechanisms.RobotHardware shootingPort(MapFixture map) {
        return shootingPort(map,System::nanoTime);
    }

    static BioBuzzAutoMechanisms.RobotHardware shootingPort(MapFixture map, java.util.function.LongSupplier clock) {
        Robot robot=new TestRobot() { @Override public void updateSensors() { } };
        robot.initMechanismsOnly(map,false);
        map.expectInitClosed();
        robot.targetFresh=true; robot.targetVisible=true; robot.targetTx=0;
        robot.targetDistanceMeters=1.95; robot.ballPresent=true; robot.ballDistanceCm=2;
        return new BioBuzzAutoMechanisms.RobotHardware(robot,clock);
    }

    static double ticks(double rpm) { return rpm*Robot.SHOOTER_TICKS_PER_REV/60; }

    /** Step until readiness commands the gate OPEN (motors must still be stopped then). */
    static long openGate(BioBuzzAutoMechanisms.RobotHardware port,long[] now,Runnable tick) {
        for(int i=0;i<250 && !port.robot.gateOpen;i++) { now[0]+=STEP_NS; tick.run(); }
        check(port.robot.gateOpen,"Continuously sampled stable speed must open the gate");
        return now[0];
    }

    /** Step until both feed motors run (after the gate-open wait). */
    static void qualifySpeed(BioBuzzAutoMechanisms.RobotHardware port,long[] now,Runnable tick) {
        for(int i=0;i<250 && !port.shootingBurstActive();i++) { now[0]+=STEP_NS; tick.run(); }
        check(port.shootingBurstActive(),"Continuously sampled stable speed must qualify the burst");
    }

    static void continuousVolley() {
        MapFixture manualMap=new MapFixture();
        Robot manual=new TestRobot(); manual.initMechanismsOnly(manualMap,false); manualMap.expectInitClosed();
        manual.updateManualFeeder(false,-Robot.INTAKE_POWER); // Working TeleOp gamepad 1 RT.
        double intakeReference=manualMap.motors.get("intake").power;
        double transmissionReference=manualMap.motors.get("transmission").power;

        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        BioBuzzAutoMechanisms mechanisms=new BioBuzzAutoMechanisms(port);
        mechanisms.observe();
        com.pedropathing.ivy.Command volley=mechanisms.command(
                BioBuzzAutoMechanisms.Action.shoot(4,7),()->now[0],reason->{throw new AssertionError(reason);});
        Runnable tick=()->{ mechanisms.update(); volley.done(); };
        volley.start();
        for(int i=0;i<3;i++) tick.run();
        check(map.gatePositions.isEmpty(),
                "Gate stays CLOSED from INIT before shooting; no cycling while spinning up");
        check(!port.robot.gateOpen && map.motors.get("intake").power==0 && map.motors.get("transmission").power==0,
                "Gate closed and both feed motors stopped below target RPM");
        map.motors.get("shooter").velocity=ticks(3050);
        tick.run();
        check(!port.robot.gateOpen,"A single in-band sample must not open the gate");
        long opened=openGate(port,now,tick);
        check(map.gatePositions.size()==1 && map.gatePositions.get(0)==Robot.GATE_OPEN,
                "One calibrated OPEN command starts the entire volley");
        check(map.motors.get("intake").power==0 && map.motors.get("transmission").power==0 && !port.shootingBurstActive(),
                "The gate opens FIRST; intake and transmission stay stopped while it travels");
        now[0]=opened+GATE_WAIT_NS-STEP_NS; tick.run();
        check(map.motors.get("intake").power==0 && map.motors.get("transmission").power==0,
                "Feed motors wait the full gate-open time");
        now[0]=opened+GATE_WAIT_NS; tick.run();
        check(port.shootingBurstActive() && map.motors.get("intake").power==intakeReference
                        && map.motors.get("transmission").power==Math.signum(transmissionReference)*Robot.TRANSMISSION_SHOOT_POWER,
                "After the gate has opened, both motors start together in RT direction (transmission at the shooting power)");
        map.motors.get("shooter").velocity=ticks(2400);
        now[0]+=500_000_000L; tick.run();
        check(port.robot.gateOpen && port.robot.shotsFired==0 && map.gatePositions.size()==1,
                "RPM dips and the old pulse duration cannot close the gate or fabricate a shot");
        // Pause between balls OFF since 2026-12-02 (heavier flywheel): both feed motors keep running.
        check(!BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL,"Auto's pause between balls is OFF");
        check(map.motors.get("intake").power==intakeReference
                        && map.motors.get("transmission").power==Math.signum(transmissionReference)*Robot.TRANSMISSION_SHOOT_POWER,
                "Both feed motors keep running through RPM dips (pause off)");
        map.motors.get("shooter").velocity=ticks(3050);
        tick.run();
        for(int ball=1;ball<=4;ball++) {
            port.robot.ballPresent=true; tick.run();
            port.robot.ballPresent=false; tick.run();
            check(port.robot.shotsFired==ball,"Count one observed ball exit, not a timed gate pulse");
            if(ball<4) {
                tick.run();
                check(port.robot.shotsFired==ball,"Repeated empty readings cannot count another ball");
                check(port.robot.gateOpen && map.gatePositions.size()==1,
                        "Keep the gate open between balls without extra servo commands");
                check(map.motors.get("intake").power==intakeReference
                                && map.motors.get("transmission").power==Math.signum(transmissionReference)*Robot.TRANSMISSION_SHOOT_POWER,
                        "Keep both motors continuously in RT direction between balls");
            }
        }
        check(!port.robot.gateOpen && map.motors.get("intake").power==0 && map.motors.get("transmission").power==0,
                "The fourth observed exit closes the gate and stops motors before another feed command");
        now[0]+=210_000_000L; mechanisms.update();
        check(volley.done(),"Four exits complete the burst after result settling");
        volley.end(com.pedropathing.ivy.behaviors.EndCondition.NATURALLY); mechanisms.stop();
        check(map.gatePositions.equals(java.util.Arrays.asList(Robot.GATE_OPEN,Robot.GATE_CLOSED)),
                "A complete four-ball volley commands CLOSED, OPEN, CLOSED exactly once each");
    }

    static void calibratedRpm() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        double[] distances={1.41,1.55,1.95,1.43,1.52};
        double[] rpm={2960,3000,3050,2965,2990};
        for(int i=0;i<distances.length;i++) {
            port.robot.targetDistanceMeters=distances[i];
            for(int frame=0;frame<BioBuzzAutoConfig.DISTANCE_FILTER_SAMPLES;frame++) {
                now[0]+=STEP_NS; port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
            }
            check(Math.abs(port.robot.targetRpm-rpm[i])<1e-8,"Use calibrated/interpolated RPM at "+distances[i]+" m");
            check(Math.abs(port.robot.flywheel.targetRpm-rpm[i])<1e-8,
                    "Send that same calibrated target to the flywheel controller (both shooter motors)");
        }
        port.robot.targetDistanceMeters=1.39;
        now[0]+=STEP_NS; port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
        check(Math.abs(port.robot.targetRpm-2990)<1e-8,"One outlier distance frame cannot change the calibrated RPM");
        port.robot.targetDistanceMeters=1.52;
        now[0]+=STEP_NS; port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
        port.robot.targetFresh=false; port.robot.targetDistanceMeters=Double.NaN;
        now[0]+=500_000_000L; port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
        check(Math.abs(port.robot.targetRpm-2990)<1e-8,"A brief tag dropout holds the last calibrated distance RPM");
        now[0]+=(long)(BioBuzzAutoConfig.DISTANCE_HOLD_SECONDS*1e9); port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
        check(port.robot.targetRpm==Robot.TELEOP_DEFAULT_RPM,"A stale distance falls back to TeleOp's no-tag table default");
        port.close();
    }

    static void stableSpeedBeforeFeeding() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        Runnable shoot=()->port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
        shoot.run();
        // The old +/-100 RPM single-sample check would accept 2951 for a 3050 target.
        map.motors.get("shooter").velocity=ticks(2951);
        for(int i=0;i<25;i++) { now[0]+=STEP_NS; shoot.run(); }
        check(!port.robot.gateOpen && map.motors.get("intake").power==0 && map.motors.get("transmission").power==0,
                "A flywheel still 99 RPM below target cannot release balls");
        map.motors.get("shooter").velocity=ticks(3050);
        for(int i=0;i<10;i++) { now[0]+=STEP_NS; shoot.run(); }
        check(!port.robot.gateOpen,"A brief crossing through target RPM is not stable readiness");
        map.motors.get("shooter").velocity=ticks(2999);
        now[0]+=STEP_NS; shoot.run();
        map.motors.get("shooter").velocity=ticks(3151);
        now[0]+=STEP_NS; shoot.run();
        check(!port.robot.gateOpen,"RPM dips and overshoot reset the qualifying window");
        map.motors.get("shooter").velocity=ticks(3050);
        for(int i=0;i<14;i++) { now[0]+=STEP_NS; shoot.run(); }
        check(!port.robot.gateOpen,"Require the complete stable-speed duration after a disturbance");
        now[0]+=200_000_000L; shoot.run();
        check(!port.robot.gateOpen,"An old sample followed by a long loop gap cannot qualify speed");
        for(int i=0;i<14;i++) { now[0]+=STEP_NS; shoot.run(); }
        check(!port.robot.gateOpen,"Rebuild the stable window from fresh samples after a gap");
        // A 100-RPM trim change must restart qualification. The new table's entire 20-RPM
        // spread is inside Auto's +/-50 window and intentionally below its 25-RPM reset threshold.
        port.robot.rpmTrim=-100;
        map.motors.get("shooter").velocity=ticks(2950);
        long targetChanged=-1;
        for(int i=0;i<40 && !port.robot.gateOpen;i++) {
            now[0]+=STEP_NS; shoot.run();
            if(targetChanged<0 && port.robot.targetRpm+port.robot.rpmTrim==2950) targetChanged=now[0];
        }
        check(targetChanged>0 && port.robot.gateOpen && port.robot.targetRpm==3050,
                "Open only after sustained measured speed at the calibrated target plus trim");
        check((now[0]-targetChanged)/1e9>=BioBuzzAutoConfig.SHOOT_READY_STABLE_SECONDS-1e-9,
                "Do not reuse stable time from the previous RPM target");
        port.robot.targetDistanceMeters=1.39;
        now[0]+=STEP_NS; shoot.run();
        check(port.robot.targetRpm==3050 && Math.abs(port.robot.flywheel.targetRpm-2950)<1e-8,
                "Distance-frame jitter cannot change the qualified RPM target during a stationary burst");
        map.motors.get("shooter").velocity=ticks(2400);
        now[0]+=STEP_NS; shoot.run();
        check(port.robot.gateOpen && port.diagnostics().contains("feed-start RPM 2950/2950")
                        && port.diagnostics().contains("min burst RPM 2400"),
                "Keep the gate open during feeding and report starting speed versus load-induced speed loss");
        port.stopOutputs();
        port.robot.rpmTrim=0;
        port.robot.targetDistanceMeters=1.39;
        map.motors.get("shooter").velocity=ticks(Robot.rpmForDistance(1.39));
        long restarted=now[0]+STEP_NS;
        now[0]=restarted; shoot.run();
        check(!port.robot.gateOpen,"A new run/volley cannot reuse the previous readiness latch");
        for(int i=0;i<2;i++) {
            now[0]+=100_000_000L; shoot.run();
            check(!port.robot.gateOpen,"Even a warm flywheel must satisfy the fresh-start minimum settle interval");
        }
        for(int i=0;i<5 && !port.robot.gateOpen;i++) { now[0]+=100_000_000L; shoot.run(); }
        check(port.robot.gateOpen && (now[0]-restarted)/1e9>=BioBuzzAutoConfig.SHOOT_MIN_SPINUP_SECONDS,
                "A repeated run can qualify with its own new stable samples");
        port.close();
    }

    static void timedContinuousVolley() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        BioBuzzAutoMechanisms mechanisms=new BioBuzzAutoMechanisms(port);
        mechanisms.observe();
        com.pedropathing.ivy.Command volley=mechanisms.command(
                BioBuzzAutoMechanisms.Action.shootFor(4,2,10),()->now[0],reason->{throw new AssertionError(reason);});
        volley.start(); mechanisms.update(); volley.done();
        now[0]+=9_500_000_000L; mechanisms.update(); volley.done();
        check(!port.robot.gateOpen && map.motors.get("intake").power==0,
                "A stalled flywheel (0 RPM) is never force-fed and gets its spin-up allowance without consuming feed time");
        map.motors.get("shooter").velocity=ticks(3050);
        mechanisms.update(); volley.done();
        qualifySpeed(port,now,()->{ mechanisms.update(); volley.done(); });
        check(port.robot.gateOpen && map.motors.get("intake").power==-Robot.INTAKE_POWER
                && map.motors.get("transmission").power==-Robot.TRANSMISSION_SHOOT_POWER,
                "Timed feed starts after speed qualification and the gate wait, in RT direction at the shooting power");
        // Keep the feeder reading occupied throughout: four separate ball edges cannot be counted.
        now[0]+=1_999_000_000L; mechanisms.update(); volley.done();
        check(port.robot.gateOpen && port.robot.shotsFired==0,
                "Continuous feed remains active for its full duration without fabricating ball counts");
        now[0]+=1_000_000L; mechanisms.update(); volley.done();
        check(!port.robot.gateOpen && map.motors.get("intake").power==0 && map.motors.get("transmission").power==0,
                "End timed feed with no further actuator output even if the feeder cannot distinguish all four balls");
        now[0]+=210_000_000L; mechanisms.update();
        check(volley.done(),"A completed timed burst does not throw the old overall mechanism timeout");
        volley.end(com.pedropathing.ivy.behaviors.EndCondition.NATURALLY); mechanisms.stop();
        check(map.gatePositions.equals(java.util.Arrays.asList(Robot.GATE_OPEN,Robot.GATE_CLOSED)),
                "Uncounted timed volley still commands the gate closed/open/closed once each");
    }

    static void forcedFeed() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        // Low battery: the flywheel holds 120 RPM under its 3050 target, outside the +/-65 band.
        map.motors.get("shooter").velocity=ticks(2930);
        long began=now[0];
        port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
        long opened=openGate(port,now,()->port.control(BioBuzzAutoMechanisms.Kind.SHOOT));
        check((opened-began)/1e9>=BioBuzzAutoConfig.SHOOT_FORCE_FEED_SECONDS && port.diagnostics().contains("forced"),
                "A flywheel that cannot settle in band is fed at the force time instead of timing out");
        qualifySpeed(port,now,()->port.control(BioBuzzAutoMechanisms.Kind.SHOOT));
        check(map.motors.get("intake").power==-Robot.INTAKE_POWER,"Forced volleys still wait for the gate before feeding");
        port.close();
    }

    /** Odometry distance fallback sets RPM and shoots once flywheel speed is steady (no turret). */
    static void odometryShotQualifies() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        double x=54.6728, y=BioBuzzAutoConfig.ROBOT_LENGTH_IN/2, pedroHeadingDeg=270;
        Robot robot=new TestRobot() { @Override public void updateSensors() { } };
        robot.initMechanismsOnly(map,false); map.expectInitClosed();
        robot.targetFresh=false; robot.targetVisible=false; robot.targetTx=Double.NaN; robot.targetDistanceMeters=Double.NaN;
        robot.ballPresent=true; robot.ballDistanceCm=2;
        BioBuzzAutoMechanisms.RobotHardware port=new BioBuzzAutoMechanisms.RobotHardware(robot,()->now[0]);
        port.headingCw=()->-pedroHeadingDeg; port.turnRateCw=()->0; port.xIn=()->x; port.yIn=()->y;
        port.setShooterIdle(true);
        port.control(BioBuzzAutoMechanisms.Kind.NONE);
        check(Math.abs(FieldGeometry.shooterForwardOffsetIn()+2.6182)<0.001,"Shooter reference is 2.62 in behind robot center");
        double range=FieldGeometry.rangeToCellIn(x,y,Math.toRadians(pedroHeadingDeg),false);
        double rpm=Robot.rpmForDistance(FieldGeometry.shotDistanceM(range));
        check(Math.abs(robot.targetRpm-rpm)<1e-6,"RPM comes from the odometry distance to the CELL ("+robot.targetRpm+" vs "+rpm+")");
        BioBuzzAutoMechanisms logged=new BioBuzzAutoMechanisms(port);
        check(logged.logRow().split(",",-1).length==BioBuzzAutoMechanisms.LOG_HEADER.split(",",-1).length,
                "Run-log rows have one value per header column: " + logged.logRow());
        map.motors.get("shooter").velocity=ticks(robot.targetRpm+robot.rpmTrim);
        long began=now[0];
        port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
        long opened=openGate(port,now,()->port.control(BioBuzzAutoMechanisms.Kind.SHOOT));
        double waited=(opened-began)/1e9;
        check(waited<1.0 && port.logRow().contains("at speed"),
                "Gate opens as soon as the flywheel is steady ("+waited+" s)");
        // Tags in view override odometry distance with the camera distance.
        port.stopOutputs();
        robot.targetFresh=true; robot.targetDistanceMeters=1.52;
        for (int i=0;i<6;i++) { now[0]+=STEP_NS; port.control(BioBuzzAutoMechanisms.Kind.NONE); }
        check(Math.abs(robot.targetRpm-Robot.rpmForDistance(1.52))<1e-6,
                "With tags in view the RPM comes from the camera distance ("+robot.targetRpm+")");
        port.close();
    }

    /** Same as TeleOp V2 (2026-11-29): the shooting feed holds the next ball while the flywheel recovers. */
    static void autoFeedWaitsForFlywheel() {
        // Off by default since 2026-12-02; the pause still works when switched back on.
        BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL=true;
        try { autoFeedWaitsForFlywheelOn(); } finally { BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL=false; }
    }

    static void autoFeedWaitsForFlywheelOn() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        Runnable tick=()->port.control(BioBuzzAutoMechanisms.Kind.SHOOT);
        tick.run();
        double target=port.robot.targetRpm+port.robot.rpmTrim;
        map.motors.get("shooter").velocity=ticks(target);
        qualifySpeed(port,now,tick);
        double shootPower=-Math.signum(Robot.TRANSMISSION_INDEX_POWER)*Robot.TRANSMISSION_SHOOT_POWER;
        now[0]+=STEP_NS; tick.run();
        check(Math.abs(map.motors.get("transmission").power-shootPower)<1e-9,
                "At target the burst feeds at the 0.70 shooting power ("+map.motors.get("transmission").power+")");
        map.motors.get("shooter").velocity=ticks(target-300); // A ball just left: the flywheel dipped.
        now[0]+=STEP_NS; tick.run();
        check(port.robot.shooterFeedBoost && map.motors.get("transmission").power==0,
                "Recovering (BOOST) holds the next ball");
        check(port.logRow().contains(",1,"),"The run log marks the feed wait: "+port.logRow());
        check(map.motors.get("intake").power!=0,"The intake keeps running while the transmission waits");
        map.motors.get("shooter").velocity=ticks(target);
        now[0]+=STEP_NS; tick.run();
        check(Math.abs(map.motors.get("transmission").power-shootPower)<1e-9,"Back at target the feed resumes");
        map.motors.get("shooter").velocity=ticks(target+Robot.FEED_OVERSPEED_RPM+40);
        now[0]+=STEP_NS; tick.run();
        check(map.motors.get("transmission").power==0,"Overshooting the target holds the next ball too");
        map.motors.get("shooter").velocity=ticks(target+Robot.FEED_OVERSPEED_RPM-30);
        now[0]+=STEP_NS; tick.run();
        check(Math.abs(map.motors.get("transmission").power-shootPower)<1e-9,"A small overshoot still feeds");
        port.close();
    }

    static void alwaysOnIntake() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        BioBuzzAutoMechanisms mechanisms=new BioBuzzAutoMechanisms(port);
        mechanisms.setFaultTolerant(true);
        mechanisms.observe();
        mechanisms.keepShooterReady(true); mechanisms.keepIntakeRunning(true);
        mechanisms.update();
        check(Robot.TRANSMISSION_INDEX_POWER==1.0 && Robot.INTAKE_POWER==1.0,
                "Transmission runs at full power like the intake (2026-11-23)");
        double in=-Robot.INTAKE_POWER, tx=-Robot.TRANSMISSION_INDEX_POWER;
        check(map.motors.get("intake").power==in && map.motors.get("transmission").power==0 && !port.robot.gateOpen,
                "With no command, the always-on intake runs only the roller; the transmission stays off");
        map.motors.get("shooter").velocity=ticks(3050);
        com.pedropathing.ivy.Command volley=mechanisms.command(
                BioBuzzAutoMechanisms.Action.shootFor(4,BioBuzzAutoConfig.SHOOT_BURST_SECONDS,BioBuzzAutoConfig.SHOOT_SPINUP_TIMEOUT_S),
                ()->now[0],reason->{throw new AssertionError(reason);});
        Runnable tick=()->{ mechanisms.update(); volley.done(); };
        volley.start(); now[0]+=STEP_NS; tick.run();
        check(map.motors.get("intake").power==in && map.motors.get("transmission").power==0 && !port.robot.gateOpen,
                "During spin-up the intake roller runs, but the transmission stops packing balls into the closed gate");
        long opened=openGate(port,now,tick);
        double relief=-Math.signum(tx)*BioBuzzAutoConfig.GATE_RELIEF_TRANSMISSION_POWER;
        check(map.motors.get("intake").power==in && map.motors.get("transmission").power==relief,
                "As the gate starts opening, the transmission briefly backs balls OFF the gate");
        now[0]=opened+Math.round(BioBuzzAutoConfig.GATE_RELIEF_SECONDS*1e9); tick.run();
        check(port.robot.gateOpen && map.motors.get("intake").power==in && map.motors.get("transmission").power==0,
                "After the back-off, the transmission waits for the gate to finish opening");
        now[0]=opened+GATE_WAIT_NS; tick.run();
        check(port.shootingBurstActive() && map.motors.get("intake").power==in
                        && map.motors.get("transmission").power==Math.signum(tx)*Robot.TRANSMISSION_SHOOT_POWER,
                "Once the gate is open, both feed the shot inward (transmission at the slower shooting power)");
        long burstEnd=now[0]+Math.round(BioBuzzAutoConfig.SHOOT_BURST_SECONDS*1e9);
        now[0]=burstEnd; tick.run();
        check(!port.robot.gateOpen && map.motors.get("intake").power==in && map.motors.get("transmission").power==0,
                "The burst closes the gate; the intake stays on and the transmission waits for the gate to close");
        now[0]=burstEnd+GATE_WAIT_NS; tick.run();
        check(map.motors.get("intake").power==in && map.motors.get("transmission").power==0,
                "After the volley the roller keeps running, but the transmission stays off until the next pickup");
        now[0]+=210_000_000L; mechanisms.update();
        check(volley.done(),"The volley still completes normally");
        volley.end(com.pedropathing.ivy.behaviors.EndCondition.NATURALLY);
        check(map.motors.get("intake").power==in,"Ending the volley command does not stop the always-on intake");
        mechanisms.manualIntake(true); mechanisms.update();
        check(map.motors.get("intake").power==-Robot.INTAKE_BALL_SEEN_POWER
                        && map.motors.get("transmission").power==-Robot.TRANSMISSION_BALL_SEEN_POWER,
                "A pickup (COLLECT) runs the transmission too, at the ball-seen powers (the sensor still sees a ball): "
                        +map.motors.get("intake").power+"/"+map.motors.get("transmission").power);
        mechanisms.manualIntake(false); mechanisms.update();
        check(map.motors.get("intake").power==in && map.motors.get("transmission").power==0,
                "Ending the pickup turns the transmission off again; the roller stays on");
        mechanisms.stop();
        check(map.motors.get("intake").power==0 && map.motors.get("transmission").power==0,"STOP still stops the intake");
    }

    /** AutoPath from volley 2 on: the gate never closes after the volley; feeding continues, then at 3180 RPM. */
    static void continuousFeedAfterVolley() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        BioBuzzAutoMechanisms mechanisms=new BioBuzzAutoMechanisms(port);
        mechanisms.keepShooterReady(true); mechanisms.keepIntakeRunning(true);
        mechanisms.observe();
        mechanisms.continueFeedingAfterShot();
        com.pedropathing.ivy.Command volley=mechanisms.command(
                BioBuzzAutoMechanisms.Action.shootFor(4,2.0,6.0),()->now[0],reason->{throw new AssertionError(reason);});
        Runnable tick=()->{ mechanisms.update(); volley.done(); };
        volley.start();
        tick.run();
        check(!port.robot.gateOpen,"Armed continuous feeding does not skip volley 2's normal spin-up gate");
        map.motors.get("shooter").velocity=ticks(3050);
        openGate(port,now,tick);
        double volleyTarget=port.robot.targetRpm+port.robot.rpmTrim;
        qualifySpeed(port,now,tick);
        double intakeFeed=map.motors.get("intake").power, transmissionFeed=map.motors.get("transmission").power;
        check(intakeFeed!=0 && transmissionFeed!=0,"Volley 2 feeds with both motors");
        int gateWrites=map.gatePositions.size();
        for(int i=0;i<150 && !volley.done();i++) { now[0]+=STEP_NS; mechanisms.update(); }
        check(volley.done(),"Volley 2's feed window still ends its command");
        volley.end(com.pedropathing.ivy.behaviors.EndCondition.NATURALLY);
        now[0]+=STEP_NS; mechanisms.update();
        check(port.robot.gateOpen && map.gatePositions.size()==gateWrites,
                "After volley 2 the gate stays OPEN (no close command)");
        check(map.motors.get("intake").power==intakeFeed && map.motors.get("transmission").power==transmissionFeed,
                "Intake and transmission keep feeding after volley 2");
        check(Math.abs(port.robot.targetRpm+port.robot.rpmTrim-volleyTarget)<1e-6,
                "Path 6: the flywheel holds volley 2's RPM");
        port.robot.targetDistanceMeters=3.0; now[0]+=STEP_NS; mechanisms.update();
        check(Math.abs(port.robot.targetRpm+port.robot.rpmTrim-volleyTarget)<1e-6,
                "A new distance reading does not change the held RPM");
        mechanisms.continuousFeedRpm(3180);
        now[0]+=STEP_NS; mechanisms.update();
        check(Math.abs(port.robot.targetRpm-3180)<1e-6,
                "Path 7 onward: the flywheel runs at a fixed 3180 RPM");
        check(port.robot.gateOpen && map.motors.get("intake").power==intakeFeed
                        && map.motors.get("transmission").power==transmissionFeed,
                "The whole shooting sequence stays on at the FLOWER");
        check(port.logRow().startsWith("CONTINUOUS"),"The run log marks continuous feeding");
        mechanisms.stop();
        check(!port.robot.gateOpen && map.motors.get("transmission").power==0 && map.motors.get("intake").power==0,
                "Cleanup still closes the gate and stops both feed motors");
    }
    static void readyShooterBetweenCommands() {
        MapFixture map=new MapFixture();
        long[] now={1_000_000_000L};
        BioBuzzAutoMechanisms.RobotHardware port=shootingPort(map,()->now[0]);
        BioBuzzAutoMechanisms mechanisms=new BioBuzzAutoMechanisms(port);
        mechanisms.setFaultTolerant(true);
        mechanisms.observe();
        mechanisms.manualIntake(false);
        check(map.gatePositions.isEmpty(),"Idle after INIT sends no extra gate command");
        mechanisms.keepShooterReady(true);
        mechanisms.update();
        check(port.robot.shooterOn && Math.abs(port.robot.flywheel.targetRpm-3050)<1e-8 && map.motors.get("shooter").power>0,
                "Ready mode spins the flywheel at the calibrated table RPM between commands");
        check(!port.robot.gateOpen && map.motors.get("intake").power==0 && map.motors.get("transmission").power==0,
                "Ready mode never opens the gate or feeds");
        mechanisms.manualIntake(true); now[0]+=STEP_NS; mechanisms.update();
        check(map.motors.get("intake").power==-Robot.INTAKE_POWER && port.robot.shooterOn,
                "Intake runs while the flywheel stays ready");
        List<String> shooterTrace=map.motors.get("shooter").trace;
        int before=shooterTrace.size();
        mechanisms.manualIntake(false);
        check(map.motors.get("intake").power==0 && !shooterTrace.subList(before,shooterTrace.size()).contains("setPower:0.0"),
                "Stopping intake does not shut the flywheel down");
        map.motors.get("shooter").velocity=ticks(3050);
        com.pedropathing.ivy.Command volley=mechanisms.command(
                BioBuzzAutoMechanisms.Action.shootFor(4,BioBuzzAutoConfig.SHOOT_BURST_SECONDS,BioBuzzAutoConfig.SHOOT_SPINUP_TIMEOUT_S),
                ()->now[0],reason->{throw new AssertionError(reason);});
        volley.start();
        long began=now[0];
        qualifySpeed(port,now,()->{ mechanisms.update(); volley.done(); });
        check((now[0]-began)/1e9<BioBuzzAutoConfig.SHOOT_MIN_SPINUP_SECONDS+BioBuzzAutoConfig.GATE_OPEN_WAIT_SECONDS+0.1,
                "A warm, aimed flywheel feeds right after the settle and gate-open waits");
        before=shooterTrace.size();
        now[0]+=Math.round(BioBuzzAutoConfig.SHOOT_BURST_SECONDS*1e9); mechanisms.update(); volley.done();
        check(!port.robot.gateOpen && map.motors.get("intake").power==0 && map.motors.get("transmission").power==0
                        && !shooterTrace.subList(before,shooterTrace.size()).contains("setPower:0.0") && port.robot.shooterOn,
                "Ending the burst closes the gate and stops feeding while the flywheel stays ready");
        now[0]+=210_000_000L; mechanisms.update();
        check(volley.done(),"Ready-mode volley completes normally");
        volley.end(com.pedropathing.ivy.behaviors.EndCondition.NATURALLY);
        mechanisms.stop();
        check(map.motors.get("shooter").power==0,"STOP shuts the ready flywheel down");
    }
}
