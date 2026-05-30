"""
Finite State Machine for the GB-1W patrol inspection system.

Supports state transitions with callbacks for entering/exiting states.
All transitions are validated against a registered transition table.
"""

from typing import Callable, Dict, List, Optional, Tuple

from .patrol_enums import PatrolEvent, PatrolState


class PatrolStateMachine:
    """
    Event-driven finite state machine for patrol orchestration.

    Usage:
        fsm = PatrolStateMachine()
        fsm.register_enter_callback(PatrolState.MOVING, on_enter_moving)
        fsm.register_exit_callback(PatrolState.MOVING, on_exit_moving)
        fsm.trigger(PatrolEvent.START)

    Properties:
        state: Current PatrolState
        previous_state: State before the last transition
    """

    def __init__(self):
        self._state: PatrolState = PatrolState.IDLE
        self._previous_state: PatrolState = PatrolState.IDLE
        self._state_history: List[Tuple[PatrolState, PatrolEvent, PatrolState]] = []

        # Transition table: (current_state, event) -> next_state
        self._transitions: Dict[Tuple[PatrolState, PatrolEvent], PatrolState] = {}
        self._enter_callbacks: Dict[PatrolState, List[Callable[[], None]]] = {}
        self._exit_callbacks: Dict[PatrolState, List[Callable[[], None]]] = {}
        self._event_callbacks: Dict[PatrolEvent, List[Callable[[], None]]] = {}

        self._setup_default_transitions()

    # ------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------

    @property
    def state(self) -> PatrolState:
        return self._state

    @property
    def previous_state(self) -> PatrolState:
        return self._previous_state

    @property
    def history(self) -> List[Tuple[PatrolState, PatrolEvent, PatrolState]]:
        return list(self._state_history)

    # ------------------------------------------------------------------
    # Callback registration
    # ------------------------------------------------------------------

    def register_enter_callback(
        self, state: PatrolState, cb: Callable[[], None]
    ) -> None:
        """Register a callback invoked when entering `state`."""
        self._enter_callbacks.setdefault(state, []).append(cb)

    def register_exit_callback(
        self, state: PatrolState, cb: Callable[[], None]
    ) -> None:
        """Register a callback invoked when exiting `state`."""
        self._exit_callbacks.setdefault(state, []).append(cb)

    def register_event_callback(
        self, event: PatrolEvent, cb: Callable[[], None]
    ) -> None:
        """Register a callback invoked when `event` is processed."""
        self._event_callbacks.setdefault(event, []).append(cb)

    # ------------------------------------------------------------------
    # Transition management
    # ------------------------------------------------------------------

    def add_transition(
        self, from_state: PatrolState, event: PatrolEvent, to_state: PatrolState
    ) -> None:
        """Register a custom transition rule."""
        self._transitions[(from_state, event)] = to_state

    # ------------------------------------------------------------------
    # Trigger
    # ------------------------------------------------------------------

    def trigger(self, event: PatrolEvent) -> bool:
        """
        Process an event. Returns True if the transition was valid and executed.

        Runs in order:
        1. Exit callbacks for current state
        2. Event callbacks
        3. Enter callbacks for next state
        """
        key = (self._state, event)

        # Allow generic pause/resume/estop from any state
        if event == PatrolEvent.PAUSE and key not in self._transitions:
            self._transitions[key] = PatrolState.PAUSED
        if event == PatrolEvent.RESUME and self._state == PatrolState.PAUSED:
            key = (PatrolState.PAUSED, PatrolEvent.RESUME)
            self._transitions[key] = self._previous_state
        if event == PatrolEvent.EMERGENCY_STOP and key not in self._transitions:
            self._transitions[key] = PatrolState.ERROR
        if event == PatrolEvent.CLEAR and self._state == PatrolState.ERROR:
            key = (PatrolState.ERROR, PatrolEvent.CLEAR)
            self._transitions[key] = PatrolState.IDLE

        next_state = self._transitions.get(key)
        if next_state is None:
            return False

        # Exit current state
        for cb in self._exit_callbacks.get(self._state, []):
            cb()

        # Event callbacks
        for cb in self._event_callbacks.get(event, []):
            cb()

        self._previous_state = self._state
        self._state = next_state
        self._state_history.append((self._previous_state, event, self._state))

        # Enter next state
        for cb in self._enter_callbacks.get(self._state, []):
            cb()

        return True

    # ------------------------------------------------------------------
    # Force state (for recovery)
    # ------------------------------------------------------------------

    def force_state(self, state: PatrolState) -> None:
        """Force transition to a state, bypassing the transition table."""
        for cb in self._exit_callbacks.get(self._state, []):
            cb()
        self._previous_state = self._state
        self._state = state
        for cb in self._enter_callbacks.get(self._state, []):
            cb()

    def reset(self) -> None:
        """Reset FSM to IDLE, clearing all history."""
        self._state = PatrolState.IDLE
        self._previous_state = PatrolState.IDLE
        self._state_history.clear()

    # ------------------------------------------------------------------
    # Default transition table
    # ------------------------------------------------------------------

    def _setup_default_transitions(self) -> None:
        transitions = [
            # Normal patrol flow
            (PatrolState.IDLE, PatrolEvent.START, PatrolState.LOADING),
            (PatrolState.LOADING, PatrolEvent.LOAD_SUCCESS, PatrolState.MOVING),
            (PatrolState.LOADING, PatrolEvent.LOAD_FAIL, PatrolState.ERROR),
            (PatrolState.MOVING, PatrolEvent.GOAL_REACHED, PatrolState.ARRIVED),
            (PatrolState.MOVING, PatrolEvent.TIMEOUT, PatrolState.RETRY),
            (PatrolState.MOVING, PatrolEvent.LOW_BATTERY, PatrolState.RETURNING),
            (PatrolState.MOVING, PatrolEvent.FAULT, PatrolState.RETURNING),
            (PatrolState.ARRIVED, PatrolEvent.GOAL_REACHED, PatrolState.INSPECTING),
            (PatrolState.INSPECTING, PatrolEvent.INSPECT_DONE, PatrolState.MOVING),
            (PatrolState.INSPECTING, PatrolEvent.ALL_COMPLETE, PatrolState.IDLE),
            (PatrolState.INSPECTING, PatrolEvent.INSPECT_FAIL, PatrolState.ERROR),
            # Retry logic
            (PatrolState.RETRY, PatrolEvent.RETRY_OK, PatrolState.MOVING),
            (PatrolState.RETRY, PatrolEvent.MAX_RETRIES, PatrolState.ERROR),
            # Return home
            (PatrolState.RETURNING, PatrolEvent.HOME_REACHED, PatrolState.IDLE),
            (PatrolState.RETURNING, PatrolEvent.FAULT, PatrolState.ERROR),
            # Error recovery
            (PatrolState.ERROR, PatrolEvent.CLEAR, PatrolState.IDLE),
            # Pause / Resume
            (PatrolState.PAUSED, PatrolEvent.RESUME, PatrolState.MOVING),
            # Manual keyboard teleop
            (PatrolState.IDLE, PatrolEvent.MANUAL_ENTER, PatrolState.MANUAL),
            (PatrolState.MANUAL, PatrolEvent.MANUAL_EXIT, PatrolState.IDLE),
            (PatrolState.MOVING, PatrolEvent.MANUAL_ENTER, PatrolState.MANUAL),
            (PatrolState.ERROR, PatrolEvent.MANUAL_ENTER, PatrolState.MANUAL),
        ]
        for from_s, ev, to_s in transitions:
            self._transitions[(from_s, ev)] = to_s
