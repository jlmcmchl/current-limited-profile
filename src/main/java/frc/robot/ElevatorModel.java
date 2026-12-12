package frc.robot;

import clprofile.Constraints;
import clprofile.DirectionLimits;
import org.wpilib.math.system.DCMotor;

/**
 * Physical elevator: a DC motor gearbox on a drum, with a stator current limit
 * and a voltage budget for the profile. Derives the profile constraints and the
 * feedforward from the same DC motor equations ElevatorSim integrates.
 *
 * <pre>
 *   force = Kt G / r * I,   I = (V - v G / (r Kv)) / R
 * </pre>
 *
 * @param name         preset name
 * @param motor        gearbox (R, Kt, Kv are for the whole gearbox)
 * @param gearing      reduction, > 1
 * @param drumRadius   m
 * @param mass         carriage mass, kg
 * @param statorLimit  stator current limit for the whole gearbox, A
 * @param profileVolts voltage the profile may plan to use; the rest of the
 *                     battery is headroom for feedback
 * @param cruiseFraction cruise cap as a fraction of the upward free speed
 * @param minHeight    m
 * @param maxHeight    m
 */
public record ElevatorModel(
        String name,
        DCMotor motor,
        double gearing,
        double drumRadius,
        double mass,
        double statorLimit,
        double profileVolts,
        double cruiseFraction,
        double minHeight,
        double maxHeight) {

    /** ElevatorSim's gravity constant; use the same value so model and plant agree exactly. */
    public static final double GRAVITY = 9.8;
    public static final double BUS_VOLTS = 12.0;

    /**
     * Exaggerated for inspection: the current limit is half the stall current at
     * the profile voltage, so back-EMF binds over the top half of the speed range
     * and every phase lasts long enough to see at a 5 ms loop.
     */
    public static ElevatorModel demo() {
        return new ElevatorModel("demo", DCMotor.getKrakenX60(1), 4, 0.03, 16, 0, 11, 0.95, 0, 2.0)
                .withStatorFractionOfStall(0.5);
    }

    /**
     * Typical FRC elevator: 2 Krakens at 60 A stator each. The exponential phase
     * is real but short (the top ~15% of speed).
     */
    public static ElevatorModel realistic() {
        return new ElevatorModel("realistic", DCMotor.getKrakenX60(2), 5, 0.02, 8, 120, 11, 0.9, 0, 2.0);
    }

    public static ElevatorModel byName(String name) {
        return "realistic".equalsIgnoreCase(name) ? realistic() : demo();
    }

    private ElevatorModel withStatorFractionOfStall(double fraction) {
        return new ElevatorModel(name, motor, gearing, drumRadius, mass,
                fraction * profileVolts / motor.R, profileVolts, cruiseFraction, minHeight, maxHeight);
    }

    /** N per A. */
    public double forcePerAmp() {
        return motor.Kt * gearing / drumRadius;
    }

    /** Back-EMF voltage at carriage speed v. */
    public double backEmf(double v) {
        return v * gearing / (drumRadius * motor.Kv);
    }

    /** Stator current (whole gearbox) at speed v with the given applied voltage. */
    public double statorCurrent(double v, double volts) {
        return (volts - backEmf(v)) / motor.R;
    }

    /** Volts to hold against gravity. */
    public double kG() {
        return mass * GRAVITY / forcePerAmp() * motor.R;
    }

    /** Volts per m/s. */
    public double kV() {
        return gearing / (drumRadius * motor.Kv);
    }

    /** Volts per m/s^2. */
    public double kA() {
        return mass / forcePerAmp() * motor.R;
    }

    /** Continuous feedforward: the voltage that produces acceleration a at speed v. */
    public double feedforward(double v, double a) {
        return kG() + kV() * v + kA() * a;
    }

    /**
     * Discrete feedforward: the constant voltage over dt that takes velocity from v
     * to vNext under v' = A v + B u - g (zero-order hold, no current limiting).
     */
    public double discreteFeedforward(double v, double vNext, double dt) {
        double a = -kV() / kA();
        double b = 1 / kA();
        double e = Math.exp(a * dt);
        return (a * (vNext - e * v) / (e - 1) + GRAVITY) / b;
    }

    /** Profile constraints, +x up, with gravity folded in per direction. */
    public Constraints constraints() {
        double aI = statorLimit * forcePerAmp() / mass;
        double stall = profileVolts / motor.R * forcePerAmp() / mass;
        double vf = profileVolts * motor.Kv / gearing * drumRadius;
        double upFree = vf * (stall - GRAVITY) / stall;
        DirectionLimits motorOnly = DirectionLimits.motor(cruiseFraction * upFree, stall, vf, aI, aI);
        return Constraints.symmetric(motorOnly).withConstantAccel(-GRAVITY);
    }
}
