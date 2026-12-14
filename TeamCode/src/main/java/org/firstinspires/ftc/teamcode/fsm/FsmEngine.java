/*
 * =========================================================================
 * FILE: FsmEngine.java
 * PACKAGE: org.firstinspires.ftc.teamcode.fsm
 *
 * DESCRIPTION:
 * A generic, single-threaded, non-blocking Finite State Machine (FSM) engine
 * built for the FIRST Tech Challenge (FTC) SDK.
 *
 * HOW IT WORKS:
 * Instead of using blocking calls (like sleep()) or background threads, this
 * engine stores state configurations in a HashMap and advances one step at a
 * time each time update() is called inside a main OpMode loop. Each state
 * supports lifecycle hooks (onEnter, onUpdate, onExit), completion checks,
 * fault interrupts, timeouts, and automatic retry recovery.
 * =========================================================================
 */

package org.firstinspires.ftc.teamcode.fsm;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;

/**
 * Generic, non-blocking Finite State Machine engine using pure FTC SDK.
 *
 * @param <S> The Enum type representing all valid states in this state machine.
 */
public class FsmEngine<S extends Enum<S>> {

    public static class StateConfig<S extends Enum<S>> {
        public Runnable onEnter = null;
        public Runnable onUpdate = null;
        public Runnable onExit = null;

        public BooleanSupplier completionCondition = null;
        public S nextState = null;

        public double timeoutSeconds = Double.POSITIVE_INFINITY;
        public BooleanSupplier faultCondition = null;
        public S recoveryState = null;
        public S fallbackState = null;
        public int maxRetries = 1;
    }

    private final Map<S, StateConfig<S>> states = new HashMap<>();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final Runnable emergencyStopHook;

    private S currentState;
    private final S terminalState;
    private final S defaultState;
    private int currentRetries = 0;
    private boolean started = false;

    /**
     * Constructs a new Finite State Machine engine.
     *
     * @param initialState      The starting state when the engine begins.
     * @param terminalState     The final state that halts execution (can be null for continuous TeleOp loops).
     * @param emergencyStopHook Optional safety callback executed immediately when a timeout or fault occurs.
     */
    public FsmEngine(S initialState, S terminalState, Runnable emergencyStopHook) {
        this.defaultState = initialState;
        this.currentState = initialState;
        this.terminalState = terminalState;
        this.emergencyStopHook = emergencyStopHook;
    }

    /**
     * Immediately overrides the active state and transitions to the target state,
     * resetting the retry counter.
     *
     * @param targetState The state to force the machine into.
     */
    public void forceState(S targetState) {
        transitionTo(targetState, false);
    }

    /**
     * Registers a state in the FSM and returns a fluent builder to configure its behavior.
     *
     * @param state The Enum state to register.
     * @return A {@link StateBuilder} instance for chaining configuration rules.
     */
    public StateBuilder register(S state) {
        StateConfig<S> config = new StateConfig<>();
        states.put(state, config);
        return new StateBuilder(config);
    }

    /**
     * Fluent builder used to attach lifecycle callbacks and transition rules to a registered state.
     */
    public class StateBuilder {
        private final StateConfig<S> cfg;

        private StateBuilder(StateConfig<S> cfg) {
            this.cfg = cfg;
        }

        /**
         * Sets an action to run once immediately upon entering this state.
         */
        public StateBuilder onEnter(Runnable onEnter) {
            cfg.onEnter = onEnter;
            return this;
        }

        /**
         * Sets an action to run continuously on every loop cycle while in this state.
         */
        public StateBuilder onUpdate(Runnable onUpdate) {
            cfg.onUpdate = onUpdate;
            return this;
        }

        /**
         * Sets an action to run once immediately before leaving this state.
         */
        public StateBuilder onExit(Runnable onExit) {
            cfg.onExit = onExit;
            return this;
        }

        /**
         * Defines the normal exit condition and destination state.
         *
         * @param condition A boolean check evaluated every update cycle.
         * @param nextState The state to transition to once {@code condition} returns true.
         */
        public StateBuilder until(BooleanSupplier condition, S nextState) {
            cfg.completionCondition = condition;
            cfg.nextState = nextState;
            return this;
        }


        /**
         * Sets the default next state without a completion condition (used primarily with timeouts).
         */
        public StateBuilder then(S nextState) {
            cfg.nextState = nextState;
            return this;
        }

        /**
         * Configures a safety timeout and recovery routing if the state runs too long.
         *
         * @param seconds       Maximum allowed duration in this state before triggering a timeout.
         * @param recoveryState State to jump to if retry attempts remain.
         * @param fallbackState State to jump to once {@code maxRetries} is exceeded.
         */
        public StateBuilder withTimeout(double seconds, S recoveryState, S fallbackState) {
            cfg.timeoutSeconds = seconds;
            cfg.recoveryState = recoveryState;
            cfg.fallbackState = fallbackState;
            return this;
        }

        /**
         * Configures an interrupt condition that triggers the emergency stop hook and recovery routing.
         */
        public StateBuilder withFaultCheck(BooleanSupplier faultCondition) {
            cfg.faultCondition = faultCondition;
            return this;
        }

        /**
         * Sets the maximum number of times the state can route to {@code recoveryState} before falling back.
         */
        public StateBuilder maxRetries(int retries) {
            cfg.maxRetries = retries;
            return this;
        }
    }

    /**
     * Initializes the state machine by entering the initial state and starting the state timer.
     */
    public void start() {
        enterState(currentState, false);
        started = true;
    }

    /**
     * Advances the state machine by one non-blocking step. Must be called repeatedly
     * inside the active OpMode loop.
     * <p>
     * Evaluation order per tick:
     * 1. Runs {@code onUpdate} for the active state.
     * 2. Checks for timeouts or fault triggers (runs emergencyStopHook & routes to recovery/fallback).
     * 3. Checks {@code completionCondition} and transitions to {@code nextState} if satisfied.
     *
     * @return {@code true} if the FSM is still running; {@code false} if it has reached {@code terminalState}.
     */
    public boolean update() {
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

        // 1. Execute continuous state logic
        if (cfg.onUpdate != null) {
            cfg.onUpdate.run();
        }

        // 2. Evaluate safety timeouts and fault conditions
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

        // 3. Evaluate normal state completion
        boolean completed = (cfg.completionCondition != null) && cfg.completionCondition.getAsBoolean();

        if (completed) {
            currentRetries = 0;
            S next = (cfg.nextState != null) ? cfg.nextState : terminalState;
            transitionTo(next, false);
        }

        return currentState != terminalState;
    }

    /**
     * Executes the current state's {@code onExit} hook and enters the target state.
     *
     * @param nextState  The state to transition into (falls back to {@code defaultState} if null).
     * @param isRecovery If true, preserves the current retry count; otherwise resets it to 0.
     */
    private void transitionTo(S nextState, boolean isRecovery) {
        StateConfig<S> oldCfg = states.get(currentState);
        if (oldCfg != null && oldCfg.onExit != null) {
            oldCfg.onExit.run();
        }
        S target = (nextState != null) ? nextState : defaultState;
        enterState(target, isRecovery);
    }

    /**
     * Updates {@code currentState}, resets the elapsed timer, and triggers the new state's {@code onEnter} hook.
     *
     * @param targetState The state being entered.
     * @param isRecovery  Whether this entry is part of a fault/timeout retry sequence.
     */
    private void enterState(S targetState, boolean isRecovery) {
        if (!isRecovery) {
            currentRetries = 0;
        }
        currentState = targetState;
        stateTimer.reset();

        StateConfig<S> newCfg = states.get(targetState);
        if (newCfg != null && newCfg.onEnter != null) {
            newCfg.onEnter.run();
        }
    }

    /**
     * Returns the currently active state.
     */
    public S getCurrentState() {
        return currentState;
    }

    /**
     * Returns the elapsed time in seconds since the current state was entered.
     */
    public double getStateSeconds() {
        return stateTimer.seconds();
    }
}
