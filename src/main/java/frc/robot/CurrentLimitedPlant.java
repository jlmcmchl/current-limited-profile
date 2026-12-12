package frc.robot;

import org.wpilib.simulation.ElevatorSim;

/**
 * ElevatorSim behind an emulated motor controller with a stator current limit.
 * The controller holds the commanded voltage for a robot loop, but enforces the
 * current limit at {@link #SUBSTEP} (like a 2 kHz onboard current loop): when
 * the commanded voltage would exceed the limit at the present speed, the applied
 * voltage is reduced to exactly the limit. The bus is a fixed 12 V.
 */
public final class CurrentLimitedPlant {
    public static final double SUBSTEP = 0.0005;

    private final ElevatorModel model;
    private final ElevatorSim sim;
    private double command;
    private double applied;
    private double current;

    public CurrentLimitedPlant(ElevatorModel model, double startHeight) {
        this.model = model;
        this.sim = new ElevatorSim(model.motor(), model.gearing(), model.mass(), model.drumRadius(),
                model.minHeight(), model.maxHeight(), true, startHeight);
    }

    public void setCommandVolts(double volts) {
        command = volts;
    }

    public void step(double dt) {
        int n = Math.max(1, (int) Math.ceil(dt / SUBSTEP - 1e-9));
        double h = dt / n;
        for (int i = 0; i < n; i++) {
            double v = sim.getVelocity();
            double emf = model.backEmf(v);
            double volts = Math.max(-ElevatorModel.BUS_VOLTS, Math.min(ElevatorModel.BUS_VOLTS, command));
            double amps = (volts - emf) / model.motor().R;
            if (Math.abs(amps) > model.statorLimit()) {
                amps = Math.copySign(model.statorLimit(), amps);
                volts = emf + amps * model.motor().R;
            }
            applied = volts;
            current = amps;
            sim.setInputVoltage(volts);
            sim.update(h);
        }
    }

    public double position() {
        return sim.getPosition();
    }

    public double velocity() {
        return sim.getVelocity();
    }

    /** Applied voltage during the last substep. */
    public double appliedVolts() {
        return applied;
    }

    /** Stator current (whole gearbox) during the last substep. */
    public double statorCurrent() {
        return current;
    }

    public void reset(double height) {
        sim.setState(height, 0);
    }
}
