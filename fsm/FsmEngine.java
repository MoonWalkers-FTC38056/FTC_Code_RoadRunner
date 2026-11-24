package org.firstinspires.ftc.teamcode.fsm;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Generic, non-blocking Finite State Machine engine for Road Runner 1.0.
 * Supports dynamic Action generation on state entry, per-state timeouts,
 * custom stall/health sensors, and automatic recovery routing.
 */
public class FsmEngine<S extends Enum<S>> {

    public static class StateConfig<S extends Enum<S>> {
        // Builds a Road Runner Action dynamically at the exact moment this state is entered
        public Supplier<Action> actionSupplier = null;
        // Runs every loop tick while inside this state (e.g., spin flywheel, run intake)
        public Runnable onUpdate = null;
        // Runs once when leaving this state (e.g., stop intake, reset servos)
        public Runnable onExit = null;

        // Normal completion condition (defaults to: active Road Runner Action has finished)
        public BooleanSupplier completionCondition = null;
        public S nextState = null;

        // Fault detection & recovery routing
        public double timeoutSeconds = Double.POSITIVE_INFINITY;
        public BooleanSupplier faultCondition = null; // e.g., physical stall or current spike
        public S recoveryState = null;                // Corrective maneuver state
        public S fallbackState = null;                // Skip-ahead state if recovery is exhausted
        public int maxRetries = 1;
    }

    private final Map<S, StateConfig<S>> states = new HashMap<>();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final Runnable emergencyStopHook;

    private S currentState;
    private S terminalState;
    private final S defaultState;
    private Action activeAction;
    private int currentRetries = 0;
    private boolean started = false;

    public FsmEngine(S initialState, S terminalState, Runnable emergencyStopHook) {
        this.defaultState = initialState;
        this.currentState = initialState;
        this.terminalState = terminalState;
        this.emergencyStopHook = emergencyStopHook;
    }

    public void forceState(S targetState) {
        transitionTo(targetState, false);
    }

    /**
     * Fluent builder to register a state dynamically.
     */
    public StateBuilder register(S state) {
        StateConfig<S> config = new StateConfig<>();
        states.put(state, config);
        return new StateBuilder(config);
    }

    public class StateBuilder {
        private final StateConfig<S> cfg;

        private StateBuilder(StateConfig<S> cfg) {
            this.cfg = cfg;
        }

        public StateBuilder action(Supplier<Action> actionSupplier) {
            cfg.actionSupplier = actionSupplier;
            return this;
        }

        public StateBuilder onUpdate(Runnable onUpdate) {
            cfg.onUpdate = onUpdate;
            return this;
        }

        public StateBuilder onExit(Runnable onExit) {
            cfg.onExit = onExit;
            return this;
        }

        public StateBuilder until(BooleanSupplier condition, S nextState) {
            cfg.completionCondition = condition;
            cfg.nextState = nextState;
            return this;
        }

        public StateBuilder then(S nextState) {
            cfg.nextState = nextState;
            return this;
        }

        public StateBuilder withTimeout(double seconds, S recoveryState, S fallbackState) {
            cfg.timeoutSeconds = seconds;
            cfg.recoveryState = recoveryState;
            cfg.fallbackState = fallbackState;
            return this;
        }

        public StateBuilder withFaultCheck(BooleanSupplier faultCondition) {
            cfg.faultCondition = faultCondition;
            return this;
        }

        public StateBuilder maxRetries(int retries) {
            cfg.maxRetries = retries;
            return this;
        }
    }

    /**
     * Call once right after waitForStart() to enter the initial state cleanly.
     */
    public void start() {
        enterState(currentState, false);
        started = true;
    }

    /**
     * Step the state machine once per OpMode loop iteration.
     * @return true while active, false once terminalState is reached.
     */
    public boolean update(TelemetryPacket packet) {
        if (!started) {
            start();
        }
        if (currentState == terminalState) {
            return false;
        }

        StateConfig<S> cfg = states.get(currentState);
        if (cfg == null) {
            transitionTo(terminalState, false);
            return false;
        }

        // 1. Run continuous mechanism logic for this state
        if (cfg.onUpdate != null) {
            cfg.onUpdate.run();
        }

        // 2. Tick the active Road Runner Action (non-blocking)
        boolean actionRunning = (activeAction != null) && activeAction.run(packet);

        // 3. Check for timeout or custom hardware/stall fault
        boolean timedOut = stateTimer.seconds() > cfg.timeoutSeconds;
        boolean faultTriggered = (cfg.faultCondition != null) && cfg.faultCondition.getAsBoolean();

        if (timedOut || faultTriggered) {
            if (emergencyStopHook != null) {
                emergencyStopHook.run();
            }
            if (cfg.recoveryState != null && currentRetries < cfg.maxRetries) {
                currentRetries++;
                transitionTo(cfg.recoveryState, true);
            } else if (cfg.fallbackState != null) {
                currentRetries = 0;
                transitionTo(cfg.fallbackState, false);
            } else if (cfg.nextState != null) {
                currentRetries = 0;
                transitionTo(cfg.nextState, false);
            } else {
                transitionTo(terminalState, false);
            }
            return currentState != terminalState;
        }

        // 4. Check normal completion (either custom condition OR Road Runner Action finished)
        boolean completed = (cfg.completionCondition != null)
                ? cfg.completionCondition.getAsBoolean()
                : !actionRunning;

        if (completed) {
            currentRetries = 0;
            S next = (cfg.nextState != null) ? cfg.nextState : terminalState;
            transitionTo(next, false);
        }

        return currentState != terminalState;
    }

    private void transitionTo(S nextState, boolean isRecovery) {
        StateConfig<S> oldCfg = states.get(currentState);
        if (oldCfg != null && oldCfg.onExit != null) {
            oldCfg.onExit.run();
        }
        S target = (nextState != null) ? nextState : defaultState;
        enterState(nextState, isRecovery);
    }

    private void enterState(S targetState, boolean isRecovery) {
        if (!isRecovery) {
            currentRetries = 0;
        }
        currentState = targetState;
        stateTimer.reset();

        StateConfig<S> newCfg = states.get(targetState);
        if (newCfg != null && newCfg.actionSupplier != null) {
            // Dynamically builds the trajectory from the robot's ACTUAL current pose
            activeAction = newCfg.actionSupplier.get();
        } else {
            activeAction = null;
        }
    }

    public S getCurrentState() {
        return currentState;
    }

    public double getStateSeconds() {
        return stateTimer.seconds();
    }
}
