package clprofile;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

class ConstraintsTest {
    // S = 40, v_f = 5, a_I = 15, d = 20, cap 4.5
    static final DirectionLimits MOTOR = DirectionLimits.motor(4.5, 40, 5, 15, 20);
    /** Same motor, capped low enough that folding in gravity keeps v_f' above cruise. */
    static final DirectionLimits LOW = DirectionLimits.motor(3.0, 40, 5, 15, 20);

    @Test
    void motorFactoryUsesTheSameLineForPlugging() {
        assertEquals(40, MOTOR.plugDecel(), 0);
        assertEquals(5, MOTOR.plugSpeed(), 0);
    }

    @Test
    void accelCrossoverIsWhereCurrentLimitMeetsBackEmf() {
        assertEquals(5 * (1 - 15.0 / 40), MOTOR.accelCrossover(), 1e-12);
        // current limit above stall: never binds, crossover clamps to zero
        assertEquals(0, DirectionLimits.motor(4.5, 40, 5, 50, 20).accelCrossover(), 0);
    }

    @Test
    void brakeCrossoverExistsOnlyWhenCurrentLimitExceedsPlugCapacity() {
        // d = 20 < S_B = 40: current-limited all the way down
        assertEquals(0, MOTOR.brakeCrossover(), 0);
        // d = 60 > S_B = 30: voltage-limited below v_B (d/S_B - 1) = 5
        DirectionLimits strong = new DirectionLimits(4.5, 15, 40, 5, 60, 30, 5);
        assertEquals(5, strong.brakeCrossover(), 1e-12);
    }

    @Test
    void maxAccelIsMinOfCurrentAndBackEmf() {
        assertEquals(15, MOTOR.maxAccel(0), 1e-12);
        assertEquals(15, MOTOR.maxAccel(3.0), 1e-12);
        assertEquals(40 * (1 - 4.0 / 5), MOTOR.maxAccel(4.0), 1e-12);
    }

    @Test
    void maxDecelIsMinOfCurrentAndPlugging() {
        DirectionLimits strong = new DirectionLimits(4.5, 15, 40, 5, 60, 30, 5);
        assertEquals(30, strong.maxDecel(0), 1e-12);
        assertEquals(30 * (1 + 2.0 / 5), strong.maxDecel(2.0), 1e-12);
        assertEquals(20, MOTOR.maxDecel(3.0), 1e-12);
    }

    @Test
    void rejectsNonPositiveOrNonFiniteParameters() {
        assertThrows(IllegalArgumentException.class, () -> DirectionLimits.motor(0, 40, 5, 15, 20));
        assertThrows(IllegalArgumentException.class, () -> DirectionLimits.motor(4.5, -40, 5, 15, 20));
        assertThrows(IllegalArgumentException.class, () -> DirectionLimits.motor(4.5, 40, 5, Double.NaN, 20));
        assertThrows(IllegalArgumentException.class, () -> DirectionLimits.motor(4.5, 40, 5, 15, 0));
        assertThrows(IllegalArgumentException.class,
                () -> new DirectionLimits(4.5, 15, 40, 5, 20, 40, Double.POSITIVE_INFINITY));
    }

    @Test
    void rejectsCruiseAtOrAboveFreeSpeed() {
        // speed only approaches v_f asymptotically, so cruise there is unreachable
        assertThrows(IllegalArgumentException.class, () -> DirectionLimits.motor(5, 40, 5, 15, 20));
        assertThrows(IllegalArgumentException.class, () -> DirectionLimits.motor(6, 40, 5, 15, 20));
    }

    @Test
    void constantAccelFoldsIntoBothSides() {
        double c = -9.81; // gravity opposing this direction
        DirectionLimits folded = LOW.withConstantAccel(c);
        for (double v = 0; v <= 3.0; v += 0.05) {
            // raw motor: accel = min(a_I, S(1 - v/v_f)) + c; decel = min(d, S(1+v/v_f)) - c
            double rawAccel = Math.min(15, 40 * (1 - v / 5)) + c;
            double rawDecel = Math.min(20, 40 * (1 + v / 5)) - c;
            assertEquals(rawAccel, folded.maxAccel(v), 1e-12, "accel at v=" + v);
            assertEquals(rawDecel, folded.maxDecel(v), 1e-12, "decel at v=" + v);
        }
    }

    @Test
    void constantAccelDoesNotMoveTheAccelCrossover() {
        assertEquals(LOW.accelCrossover(), LOW.withConstantAccel(-9.81).accelCrossover(), 1e-12);
        assertEquals(LOW.accelCrossover(), LOW.withConstantAccel(9.81).accelCrossover(), 1e-12);
    }

    @Test
    void rejectsLoadTheMotorCannotOvercome() {
        // current-limited accel 15 cannot lift against 16
        assertThrows(IllegalArgumentException.class, () -> LOW.withConstantAccel(-16));
    }

    @Test
    void rejectsLoadThatPullsFreeSpeedBelowCruise() {
        // S' = 40 - 9.81, v_f' = 5 * 30.19/40 = 3.77 < cap 4.5
        assertThrows(IllegalArgumentException.class, () -> MOTOR.withConstantAccel(-9.81));
    }

    @Test
    void symmetricUsesOneSetForBothDirections() {
        Constraints c = Constraints.symmetric(MOTOR);
        assertSame(c.positive(), c.negative());
    }

    @Test
    void constraintsFoldConstantAccelWithOppositeSignPerDirection() {
        // gravity -9.81 along +x opposes upward motion and helps downward motion
        DirectionLimits up = DirectionLimits.motor(3.0, 40, 5, 15, 20);
        Constraints g = Constraints.symmetric(up).withConstantAccel(-9.81);
        assertEquals(15 - 9.81, g.positive().maxAccel(0), 1e-12);
        assertEquals(15 + 9.81, g.negative().maxAccel(0), 1e-12);
        assertEquals(20 + 9.81, g.positive().maxDecel(1), 1e-12);
        assertEquals(20 - 9.81, g.negative().maxDecel(1), 1e-12);
    }
}
