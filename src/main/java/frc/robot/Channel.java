package frc.robot;

import clprofile.Constraints;
import clprofile.MotionState;
import clprofile.Sample;
import org.wpilib.telemetry.Telemetry;

/**
 * One elevator: a planner, a controller, and a simulated current-limited plant.
 * Both elevators in the demo run this same code; only the planner differs.
 */
final class Channel {
    /** Feedback gains on top of the model feedforward; small, since feedforward is exact. */
    static final double KP = 40; // V/m
    static final double KD = 2; // V/(m/s)
    static final double SETTLED_POSITION = 0.005;
    static final double SETTLED_VELOCITY = 0.05;

    final String name;
    private final Planners.Planner planner;
    private final ElevatorModel model;
    private final Constraints constraints;
    final CurrentLimitedPlant plant;
    private MotionState setpoint;
    private Sample last = new Sample(0, 0, 0);
    private MotionState goal;
    private double ffVolts;
    private double command;
    private double moveStart = Double.NaN;
    private double plannedDuration = Double.NaN;

    Channel(String name, Planners.Planner planner, ElevatorModel model, double startHeight) {
        this.name = name;
        this.planner = planner;
        this.model = model;
        this.constraints = model.constraints();
        this.plant = new CurrentLimitedPlant(model, startHeight);
        this.setpoint = new MotionState(startHeight, 0);
        this.goal = setpoint;
    }

    /** Disabled: no output; keep the setpoint on the mechanism so enabling is bumpless. */
    void disabled() {
        setpoint = new MotionState(plant.position(), plant.velocity());
        last = new Sample(setpoint.position(), setpoint.velocity(), 0);
        goal = setpoint;
        ffVolts = 0;
        command = 0;
        plant.setCommandVolts(0);
    }

    void enabled(MotionState newGoal, double now, double dt) {
        if (!newGoal.equals(goal)) {
            goal = newGoal;
            moveStart = now;
            plannedDuration = planner.timeLeft(setpoint, goal);
            Telemetry.log("Elevator/" + name + "/move/plannedDuration", plannedDuration);
        }
        Sample next = planner.next(dt, setpoint, goal);
        ffVolts = model.discreteFeedforward(setpoint.velocity(), next.velocity(), dt);
        double fb = KP * (setpoint.position() - plant.position()) + KD * (setpoint.velocity() - plant.velocity());
        command = ffVolts + fb;
        plant.setCommandVolts(command);
        last = new Sample(setpoint.position(), setpoint.velocity(), next.acceleration());
        setpoint = next.state();

        if (!Double.isNaN(moveStart)
                && Math.abs(plant.position() - goal.position()) < SETTLED_POSITION
                && Math.abs(plant.velocity()) < SETTLED_VELOCITY) {
            Telemetry.log("Elevator/" + name + "/move/actualDuration", now - moveStart);
            moveStart = Double.NaN;
        }
    }

    double lastSetpointPosition() {
        return last.position();
    }

    void simulate(double dt) {
        plant.step(dt);
    }

    void log() {
        String p = "Elevator/" + name + "/";
        double v = last.velocity();
        Telemetry.log(p + "goal", goal.position());
        Telemetry.log(p + "setpoint/position", last.position());
        Telemetry.log(p + "setpoint/velocity", v);
        Telemetry.log(p + "setpoint/acceleration", last.acceleration());
        Telemetry.log(p + "measured/position", plant.position());
        Telemetry.log(p + "measured/velocity", plant.velocity());
        Telemetry.log(p + "error/position", last.position() - plant.position());
        Telemetry.log(p + "volts/feedforward", ffVolts);
        Telemetry.log(p + "volts/command", command);
        Telemetry.log(p + "volts/applied", plant.appliedVolts());
        Telemetry.log(p + "current/stator", plant.statorCurrent());
        // net acceleration the mechanism can make at the setpoint velocity (gravity included)
        Telemetry.log(p + "limits/accelMax", accelBound(v, +1));
        Telemetry.log(p + "limits/accelMin", accelBound(v, -1));
        Telemetry.log(p + "phase", planner.phase(setpoint, goal));
        Telemetry.log(p + "timeLeft", planner.timeLeft(setpoint, goal));
    }

    /** Signed acceleration bound pushing toward +x (effort +1) or -x (effort -1) at velocity v. */
    private double accelBound(double v, double effort) {
        if (effort > 0) {
            return v >= 0 ? constraints.positive().maxAccel(v) : constraints.negative().maxDecel(-v);
        }
        return v <= 0 ? -constraints.negative().maxAccel(-v) : -constraints.positive().maxDecel(v);
    }
}
