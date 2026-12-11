package org.firstinspires.ftc.teamcode.fsm;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;

/**
 * Generic, non-blocking Finite State Machine engine using pure FTC SDK.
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

    public FsmEngine(S initialState, S terminalState, Runnable emergencyStopHook) {
        this.defaultState = initialState;
        this.currentState = initialState;
        this.terminalState = terminalState;
        this.emergencyStopHook = emergencyStopHook;
    }

    public void forceState(S targetState) {
        transitionTo(targetState, false);
    }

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

        public StateBuilder onEnter(Runnable onEnter) {
            cfg.onEnter = onEnter;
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

    public void start() {
        enterState(currentState, false);
        started = true;
    }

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

        if (cfg.onUpdate != null) {
            cfg.onUpdate.run();
        }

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

        boolean completed = (cfg.completionCondition != null) && cfg.completionCondition.getAsBoolean();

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
        enterState(target, isRecovery);
    }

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

    public S getCurrentState() {
        return currentState;
    }

    public double getStateSeconds() {
        return stateTimer.seconds();
    }
}
