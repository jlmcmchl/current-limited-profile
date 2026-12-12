package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import clprofile.CurrentLimitedProfile;
import clprofile.MotionState;
import clprofile.Plan;
import clprofile.Sample;
import clprofile.Segment;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.Models;
import org.wpilib.math.trajectory.TrapezoidProfile;

class ElevatorModelTest {
    static final ElevatorModel DEMO = ElevatorModel.demo();
    static final ElevatorModel REAL = ElevatorModel.realistic();

    @Test
    void constraintsMatchHandDerivedPhysics() {
        for (ElevatorModel m : new ElevatorModel[] { DEMO, REAL }) {
            double forcePerAmp = m.motor().Kt * m.gearing() / m.drumRadius();
            double aI = m.statorLimit() * forcePerAmp / m.mass();
            double stall = m.profileVolts() / m.motor().R * forcePerAmp / m.mass();
            double vf = m.profileVolts() * m.motor().Kv / m.gearing() * m.drumRadius();
            var up = m.constraints().positive();
            var down = m.constraints().negative();
            assertEquals(aI - ElevatorModel.GRAVITY, up.currentAccel(), 1e-9);
            assertEquals(aI + ElevatorModel.GRAVITY, down.currentAccel(), 1e-9);
            assertEquals(stall - ElevatorModel.GRAVITY, up.stallAccel(), 1e-9);
            assertEquals(vf * (stall - ElevatorModel.GRAVITY) / stall, up.freeSpeed(), 1e-9);
            assertEquals(aI + ElevatorModel.GRAVITY, up.currentDecel(), 1e-9);
        }
    }

    @Test
    void feedforwardInvertsWpilibsElevatorPlant() {
        // WPILib's own model: v' = A v + B u - 9.8 (ElevatorSim adds gravity)
        var plant = Models.elevatorFromPhysicalConstants(DEMO.motor(), DEMO.mass(), DEMO.drumRadius(), DEMO.gearing());
        double a = plant.getA(1, 1);
        double b = plant.getB(1, 0);
        for (double v = -3; v <= 3; v += 0.25) {
            for (double acc = -20; acc <= 20; acc += 2.5) {
                double u = DEMO.feedforward(v, acc);
                assertEquals(acc, a * v + b * u - 9.8, 1e-9, "v=" + v + " a=" + acc);
            }
        }
    }

    @Test
    void profileSamplesRespectCurrentAndVoltageAndSaturateOne() {
        CurrentLimitedProfile prof = new CurrentLimitedProfile(DEMO.constraints());
        for (double[] move : new double[][] { { 0.1, 1.7 }, { 1.7, 0.1 }, { 0.4, 0.9 }, { 1.2, 0.3 } }) {
            Plan p = prof.plan(new MotionState(move[0], 0), new MotionState(move[1], 0));
            for (Segment s : p.segments()) {
                for (double f = 0.01; f < 1; f += 0.07) {
                    double tau = f * s.duration();
                    double v = s.velocityAt(tau);
                    double acc = s.accelerationAt(tau);
                    double volts = DEMO.feedforward(v, acc);
                    double amps = DEMO.statorCurrent(v, volts);
                    String where = String.format("move %s v=%.3f a=%.3f", java.util.Arrays.toString(move), v, acc);
                    assertTrue(Math.abs(amps) <= DEMO.statorLimit() + 1e-6, "current " + amps + " at " + where);
                    assertTrue(Math.abs(volts) <= DEMO.profileVolts() + 1e-9, "volts " + volts + " at " + where);
                    boolean cruise = s.alpha() == 0 && s.beta() == 0;
                    boolean currentSat = Math.abs(Math.abs(amps) - DEMO.statorLimit()) < 1e-6;
                    boolean voltageSat = Math.abs(Math.abs(volts) - DEMO.profileVolts()) < 1e-9;
                    assertTrue(cruise || currentSat || voltageSat, "nothing saturated at " + where);
                }
            }
        }
    }

    @Test
    void feedforwardAloneTracksTheProfileInTheCurrentLimitedSim() {
        double err = ElevatorHarness.feedforwardOnlyTrackingError(DEMO, 0.1, 1.7, Planners.clprofile(DEMO));
        assertTrue(err < 0.003, "max tracking error " + err);
        double down = ElevatorHarness.feedforwardOnlyTrackingError(DEMO, 1.7, 0.1, Planners.clprofile(DEMO));
        assertTrue(down < 0.003, "max tracking error going down " + down);
    }

    @Test
    void trapezoidWithTheSameNominalAccelCannotBeTracked() {
        // Same current-limited accel and cap, but no back-EMF: asks for more than
        // the motor has above v*, so feedforward alone falls behind.
        var c = DEMO.constraints().positive();
        var trap = Planners.wpilibTrapezoid(new TrapezoidProfile.Constraints(c.maxVelocity(), c.currentAccel()));
        double err = ElevatorHarness.feedforwardOnlyTrackingError(DEMO, 0.1, 1.7, trap);
        assertTrue(err > 0.02, "expected the trapezoid to be untrackable, error " + err);
    }

    @Test
    void currentLimitedPlantClampsStatorCurrent() {
        CurrentLimitedPlant plant = new CurrentLimitedPlant(DEMO, 0.5);
        plant.setCommandVolts(12);
        plant.step(0.005);
        assertEquals(DEMO.statorLimit(), plant.statorCurrent(), 1e-6);
        assertTrue(plant.appliedVolts() < 12, "limiter must reduce applied voltage at low speed");
    }
}
