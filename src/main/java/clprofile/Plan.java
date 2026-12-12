package clprofile;

import java.util.List;

/**
 * A complete profile from a start state to a goal, as contiguous closed-form
 * segments. Immutable.
 */
public final class Plan {
    private final MotionState start;
    private final MotionState goal;
    private final List<Segment> segments;
    private final double duration;
    private final double peakVelocity;
    private final int rootIterations;

    Plan(MotionState start, MotionState goal, List<Segment> segments, double peakVelocity, int rootIterations) {
        this.start = start;
        this.goal = goal;
        this.segments = List.copyOf(segments);
        this.duration = this.segments.isEmpty() ? 0 : this.segments.get(this.segments.size() - 1).endTime();
        this.peakVelocity = peakVelocity;
        this.rootIterations = rootIterations;
    }

    /** Total time from start to goal, s. */
    public double duration() {
        return duration;
    }

    /** The segments, in time order, tiling [0, duration]. */
    public List<Segment> segments() {
        return segments;
    }

    /**
     * Signed velocity at the switch from the first push to the second (the cruise
     * velocity if the plan cruises).
     */
    public double peakVelocity() {
        return peakVelocity;
    }

    /** Newton iterations used to find the switch point (0 when closed-form). */
    public int rootIterations() {
        return rootIterations;
    }

    /** The goal (with velocity clamped to the caps). */
    public MotionState goal() {
        return goal;
    }

    /**
     * The profile at time t since the start. Before the start, the start state;
     * at or after the end, the goal with zero acceleration. At a segment boundary,
     * the later segment.
     */
    public Sample sample(double t) {
        if (segments.isEmpty() || t >= duration)
            return new Sample(goal.position(), goal.velocity(), 0);
        if (t <= 0) {
            Segment first = segments.get(0);
            return new Sample(start.position(), start.velocity(), first.accelerationAt(0));
        }
        Segment s = segments.get(indexAt(t));
        double tau = t - s.startTime();
        return new Sample(s.positionAt(tau), s.velocityAt(tau), s.accelerationAt(tau));
    }

    /** Index of the last segment starting at or before t. */
    private int indexAt(double t) {
        int lo = 0;
        int hi = segments.size() - 1;
        while (lo < hi) {
            int mid = (lo + hi + 1) >>> 1;
            if (segments.get(mid).startTime() <= t)
                lo = mid;
            else
                hi = mid - 1;
        }
        return lo;
    }

    @Override
    public String toString() {
        StringBuilder b = new StringBuilder(String.format(
                "Plan[%s -> %s, %.6f s, peak %.6f, %d iters]", start, goal, duration, peakVelocity, rootIterations));
        for (Segment s : segments)
            b.append("\n  ").append(s);
        return b.toString();
    }
}
