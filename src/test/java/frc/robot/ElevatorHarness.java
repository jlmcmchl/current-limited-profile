package frc.robot;

import clprofile.MotionState;
import clprofile.Sample;
import org.wpilib.hardware.hal.HAL;

/** Test helper: drive the current-limited sim with feedforward only. */
final class ElevatorHarness {
    static final double DT = 0.005;

    static {
        // ElevatorSim reads the (simulated) battery voltage through HAL.
        HAL.initialize();
    }

    private ElevatorHarness() {
    }

    /**
     * Run from rest at `from` to `to` with no feedback; return the worst position
     * error between plant and setpoint.
     */
    static double feedforwardOnlyTrackingError(ElevatorModel model, double from, double to, Planners.Planner planner) {
        CurrentLimitedPlant plant = new CurrentLimitedPlant(model, from);
        MotionState setpoint = new MotionState(from, 0);
        MotionState goal = new MotionState(to, 0);
        double end = planner.timeLeft(setpoint, goal) + 0.5;
        double worst = 0;
        for (double t = 0; t < end; t += DT) {
            Sample next = planner.next(DT, setpoint, goal);
            plant.setCommandVolts(model.discreteFeedforward(setpoint.velocity(), next.velocity(), DT));
            plant.step(DT);
            setpoint = next.state();
            worst = Math.max(worst, Math.abs(plant.position() - setpoint.position()));
        }
        return worst;
    }
}
