package frc.robot;

import clprofile.CurrentLimitedProfile;
import clprofile.MotionState;
import clprofile.Plan;
import clprofile.Sample;
import clprofile.Segment;
import org.wpilib.math.trajectory.TrapezoidProfile;

/** Setpoint generators, behind one interface so both elevators run identical code. */
public final class Planners {
    private Planners() {
    }

    /** One loop of setpoint generation. */
    public interface Planner {
        /** The setpoint dt after the given one. */
        Sample next(double dt, MotionState setpoint, MotionState goal);

        /** Seconds until the goal from the given setpoint. */
        double timeLeft(MotionState setpoint, MotionState goal);

        /** Which regime the setpoint is in, for display. */
        default String phase(MotionState setpoint, MotionState goal) {
            return "";
        }
    }

    public static Planner clprofile(ElevatorModel model) {
        CurrentLimitedProfile profile = new CurrentLimitedProfile(model.constraints());
        return new Planner() {
            @Override
            public Sample next(double dt, MotionState setpoint, MotionState goal) {
                return profile.calculate(dt, setpoint, goal);
            }

            @Override
            public double timeLeft(MotionState setpoint, MotionState goal) {
                return profile.timeLeftUntil(setpoint, goal);
            }

            @Override
            public String phase(MotionState setpoint, MotionState goal) {
                Plan p = profile.plan(setpoint, goal);
                if (p.segments().isEmpty())
                    return "done";
                Segment s = p.segments().get(0);
                if (s.alpha() == 0 && s.beta() == 0)
                    return "cruise";
                double v = s.startVelocity() != 0 ? s.startVelocity() : s.velocityAt(s.duration());
                String dir = Math.signum(s.accelerationAt(0)) == Math.signum(v) ? "accel" : "brake";
                return dir + (s.beta() == 0 ? " (current limit)" : " (voltage limit)");
            }
        };
    }

    /** WPILib TrapezoidProfile; acceleration is the finite difference over dt. */
    public static Planner wpilibTrapezoid(TrapezoidProfile.Constraints constraints) {
        TrapezoidProfile profile = new TrapezoidProfile(constraints);
        return new Planner() {
            @Override
            public Sample next(double dt, MotionState setpoint, MotionState goal) {
                var s = profile.calculate(dt, new TrapezoidProfile.State(setpoint.position(), setpoint.velocity()),
                        new TrapezoidProfile.State(goal.position(), goal.velocity()));
                return new Sample(s.position, s.velocity, (s.velocity - setpoint.velocity()) / dt);
            }

            @Override
            public double timeLeft(MotionState setpoint, MotionState goal) {
                return profile.timeLeftUntil(new TrapezoidProfile.State(setpoint.position(), setpoint.velocity()),
                        new TrapezoidProfile.State(goal.position(), goal.velocity()));
            }
        };
    }
}
