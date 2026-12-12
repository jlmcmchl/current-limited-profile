package frc.robot;

import clprofile.MotionState;
import org.wpilib.driverstation.Joystick;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color8Bit;

/**
 * Two simulated elevators with identical hardware and controllers. The left one
 * follows the current-limited exponential profile; the right one follows WPILib's
 * TrapezoidProfile with the same current-limited acceleration and cruise cap,
 * which ignores back-EMF.
 *
 * <ul>
 * <li>Autonomous: a looping script of moves, including a mid-move retarget.
 * <li>Teleop: joystick buttons 1-4 go to 0.1, 0.6, 1.1, 1.7 m.
 * </ul>
 *
 * Set ELEVATOR_PRESET=realistic for a typical FRC elevator; the default "demo"
 * preset exaggerates the current limit so every phase is easy to see.
 */
public class Robot extends TimedRobot {
    static final double DT = 0.005;

    /** Autonomous script: {start time, goal height}; loops every SCRIPT_PERIOD. */
    static final double[][] SCRIPT = {
            { 0.0, 1.70 }, // long move up: current limit, back-EMF, cruise, brake
            { 1.3, 0.10 }, // long move down: gravity helps
            { 2.6, 1.20 },
            { 2.85, 0.40 }, // retarget while moving up: replan from a moving setpoint
            { 4.1, 0.80 }, // short move: never leaves the current-limited regime
            { 5.0, 1.85 },
            { 6.3, 0.10 } };
    static final double SCRIPT_PERIOD = 7.6;
    static final double[] BUTTON_HEIGHTS = { 0.1, 0.6, 1.1, 1.7 };

    private final ElevatorModel model;
    private final Channel profiled;
    private final Channel trapezoid;
    private final Joystick stick = new Joystick(0);
    private final Mechanism2d mech = new Mechanism2d(1.2, 2.3);
    private final MechanismLigament2d[] carriage = new MechanismLigament2d[2];
    private final MechanismLigament2d[] ghost = new MechanismLigament2d[2];
    private MotionState goal;
    private double autoStart;

    public Robot() {
        super(DT);
        DataLogManager.start();
        model = ElevatorModel.byName(System.getenv().getOrDefault("ELEVATOR_PRESET", "demo"));
        var up = model.constraints().positive();
        profiled = new Channel("clprofile", Planners.clprofile(model), model, 0.1);
        trapezoid = new Channel("trapezoid",
                Planners.wpilibTrapezoid(new TrapezoidProfile.Constraints(up.maxVelocity(), up.currentAccel())),
                model, 0.1);
        goal = new MotionState(0.1, 0);

        Channel[] channels = { profiled, trapezoid };
        Color8Bit[] colors = { new Color8Bit(40, 160, 255), new Color8Bit(255, 140, 40) };
        for (int i = 0; i < 2; i++) {
            double x = 0.3 + 0.6 * i;
            MechanismRoot2d root = mech.getRoot(channels[i].name, x, 0.1);
            carriage[i] = root.append(new MechanismLigament2d("carriage", 0.1, 90, 14, colors[i]));
            MechanismRoot2d ghostRoot = mech.getRoot(channels[i].name + " setpoint", x + 0.12, 0.1);
            ghost[i] = ghostRoot.append(new MechanismLigament2d("setpoint", 0.1, 90, 3, new Color8Bit(200, 200, 200)));
        }

        Telemetry.log("Elevator/preset", model.name());
        Telemetry.log("Elevator/limits/statorCurrent", model.statorLimit());
        Telemetry.log("Elevator/limits/profileVolts", model.profileVolts());
        Telemetry.log("Elevator/limits/up", model.constraints().positive().toString());
        Telemetry.log("Elevator/limits/down", model.constraints().negative().toString());
    }

    @Override
    public void disabledPeriodic() {
        profiled.disabled();
        trapezoid.disabled();
        goal = new MotionState(profiled.plant.position(), 0);
    }

    @Override
    public void autonomousInit() {
        autoStart = Timer.getTimestamp();
    }

    @Override
    public void autonomousPeriodic() {
        double t = (Timer.getTimestamp() - autoStart) % SCRIPT_PERIOD;
        double height = SCRIPT[0][1];
        for (double[] step : SCRIPT)
            if (t >= step[0])
                height = step[1];
        goal = new MotionState(height, 0);
        runEnabled();
    }

    @Override
    public void teleopPeriodic() {
        for (int b = 0; b < BUTTON_HEIGHTS.length; b++)
            if (stick.getRawButtonPressed(b + 1))
                goal = new MotionState(BUTTON_HEIGHTS[b], 0);
        runEnabled();
    }

    private void runEnabled() {
        double now = Timer.getTimestamp();
        profiled.enabled(goal, now, DT);
        trapezoid.enabled(goal, now, DT);
    }

    @Override
    public void robotPeriodic() {
        Channel[] channels = { profiled, trapezoid };
        for (int i = 0; i < 2; i++) {
            channels[i].log();
            carriage[i].setLength(Math.max(0.02, channels[i].plant.position()));
        }
        ghost[0].setLength(Math.max(0.02, readSetpoint(profiled)));
        ghost[1].setLength(Math.max(0.02, readSetpoint(trapezoid)));
        Telemetry.log("Elevator/mechanism", mech);
        Telemetry.log("Elevator/goal", goal.position());
    }

    @Override
    public void simulationPeriodic() {
        profiled.simulate(DT);
        trapezoid.simulate(DT);
    }

    private static double readSetpoint(Channel c) {
        return c.lastSetpointPosition();
    }
}
