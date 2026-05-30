#!/usr/bin/env python3
"""Tests for the GB-1W patrol state machine."""

import unittest

from gb_1w_patrol.patrol_enums import PatrolEvent, PatrolState
from gb_1w_patrol.patrol_state_machine import PatrolStateMachine


class TestPatrolStateMachine(unittest.TestCase):
    """Unit tests for PatrolStateMachine."""

    def test_initial_state_is_idle(self):
        fsm = PatrolStateMachine()
        self.assertEqual(fsm.state, PatrolState.IDLE)

    def test_start_transitions_to_loading(self):
        fsm = PatrolStateMachine()
        self.assertTrue(fsm.trigger(PatrolEvent.START))
        self.assertEqual(fsm.state, PatrolState.LOADING)

    def test_load_success_to_moving(self):
        fsm = PatrolStateMachine()
        fsm.trigger(PatrolEvent.START)
        self.assertTrue(fsm.trigger(PatrolEvent.LOAD_SUCCESS))
        self.assertEqual(fsm.state, PatrolState.MOVING)

    def test_load_fail_to_error(self):
        fsm = PatrolStateMachine()
        fsm.trigger(PatrolEvent.START)
        self.assertTrue(fsm.trigger(PatrolEvent.LOAD_FAIL))
        self.assertEqual(fsm.state, PatrolState.ERROR)

    def test_emergency_stop_from_any_state(self):
        fsm = PatrolStateMachine()
        fsm.trigger(PatrolEvent.START)
        fsm.trigger(PatrolEvent.LOAD_SUCCESS)
        self.assertEqual(fsm.state, PatrolState.MOVING)
        self.assertTrue(fsm.trigger(PatrolEvent.EMERGENCY_STOP))
        self.assertEqual(fsm.state, PatrolState.ERROR)

    def test_clear_error_to_idle(self):
        fsm = PatrolStateMachine()
        fsm.force_state(PatrolState.ERROR)
        self.assertEqual(fsm.state, PatrolState.ERROR)
        self.assertTrue(fsm.trigger(PatrolEvent.CLEAR))
        self.assertEqual(fsm.state, PatrolState.IDLE)

    def test_pause_resume(self):
        fsm = PatrolStateMachine()
        fsm.force_state(PatrolState.MOVING)
        self.assertTrue(fsm.trigger(PatrolEvent.PAUSE))
        self.assertEqual(fsm.state, PatrolState.PAUSED)
        self.assertTrue(fsm.trigger(PatrolEvent.RESUME))
        self.assertEqual(fsm.state, PatrolState.MOVING)

    def test_invalid_transition_returns_false(self):
        fsm = PatrolStateMachine()
        # Can't go from IDLE to GOAL_REACHED directly
        self.assertFalse(fsm.trigger(PatrolEvent.GOAL_REACHED))
        self.assertEqual(fsm.state, PatrolState.IDLE)

    def test_manual_mode_transitions(self):
        fsm = PatrolStateMachine()
        self.assertTrue(fsm.trigger(PatrolEvent.MANUAL_ENTER))
        self.assertEqual(fsm.state, PatrolState.MANUAL)
        self.assertTrue(fsm.trigger(PatrolEvent.MANUAL_EXIT))
        self.assertEqual(fsm.state, PatrolState.IDLE)

    def test_manual_from_moving(self):
        fsm = PatrolStateMachine()
        fsm.force_state(PatrolState.MOVING)
        self.assertTrue(fsm.trigger(PatrolEvent.MANUAL_ENTER))
        self.assertEqual(fsm.state, PatrolState.MANUAL)
        self.assertTrue(fsm.trigger(PatrolEvent.MANUAL_EXIT))
        self.assertEqual(fsm.state, PatrolState.IDLE)

    def test_enter_callback_invoked(self):
        fsm = PatrolStateMachine()
        called = []

        def on_enter_loading():
            called.append(True)

        fsm.register_enter_callback(PatrolState.LOADING, on_enter_loading)
        fsm.trigger(PatrolEvent.START)
        self.assertEqual(len(called), 1)

    def test_exit_callback_invoked(self):
        fsm = PatrolStateMachine()
        called = []

        def on_exit_idle():
            called.append(True)

        fsm.register_exit_callback(PatrolState.IDLE, on_exit_idle)
        fsm.trigger(PatrolEvent.START)
        self.assertEqual(len(called), 1)

    def test_event_callback_invoked(self):
        fsm = PatrolStateMachine()
        called = []

        def on_start():
            called.append(True)

        fsm.register_event_callback(PatrolEvent.START, on_start)
        fsm.trigger(PatrolEvent.START)
        self.assertEqual(len(called), 1)

    def test_force_state(self):
        fsm = PatrolStateMachine()
        fsm.force_state(PatrolState.ERROR)
        self.assertEqual(fsm.state, PatrolState.ERROR)

    def test_reset(self):
        fsm = PatrolStateMachine()
        fsm.force_state(PatrolState.MOVING)
        fsm.reset()
        self.assertEqual(fsm.state, PatrolState.IDLE)
        self.assertEqual(fsm.previous_state, PatrolState.IDLE)

    def test_full_patrol_flow(self):
        """Test a complete patrol flow end-to-end."""
        fsm = PatrolStateMachine()

        # Start
        self.assertTrue(fsm.trigger(PatrolEvent.START))
        self.assertEqual(fsm.state, PatrolState.LOADING)

        # Load success
        self.assertTrue(fsm.trigger(PatrolEvent.LOAD_SUCCESS))
        self.assertEqual(fsm.state, PatrolState.MOVING)

        # Reach waypoint
        self.assertTrue(fsm.trigger(PatrolEvent.GOAL_REACHED))
        self.assertEqual(fsm.state, PatrolState.ARRIVED)

        # Start inspection
        self.assertTrue(fsm.trigger(PatrolEvent.GOAL_REACHED))
        self.assertEqual(fsm.state, PatrolState.INSPECTING)

        # Inspection done, move to next
        self.assertTrue(fsm.trigger(PatrolEvent.INSPECT_DONE))
        self.assertEqual(fsm.state, PatrolState.MOVING)

    def test_retry_flow(self):
        """Test retry logic."""
        fsm = PatrolStateMachine()
        fsm.force_state(PatrolState.MOVING)

        # Timeout triggers retry
        self.assertTrue(fsm.trigger(PatrolEvent.TIMEOUT))
        self.assertEqual(fsm.state, PatrolState.RETRY)

        # Retry OK goes back to moving
        self.assertTrue(fsm.trigger(PatrolEvent.RETRY_OK))
        self.assertEqual(fsm.state, PatrolState.MOVING)

    def test_max_retries(self):
        """Test max retries triggers error."""
        fsm = PatrolStateMachine()
        fsm.force_state(PatrolState.RETRY)
        self.assertTrue(fsm.trigger(PatrolEvent.MAX_RETRIES))
        self.assertEqual(fsm.state, PatrolState.ERROR)

    def test_returning_flow(self):
        """Test return-to-home flow."""
        fsm = PatrolStateMachine()
        fsm.force_state(PatrolState.MOVING)
        self.assertTrue(fsm.trigger(PatrolEvent.LOW_BATTERY))
        self.assertEqual(fsm.state, PatrolState.RETURNING)
        self.assertTrue(fsm.trigger(PatrolEvent.HOME_REACHED))
        self.assertEqual(fsm.state, PatrolState.IDLE)


if __name__ == "__main__":
    unittest.main()
