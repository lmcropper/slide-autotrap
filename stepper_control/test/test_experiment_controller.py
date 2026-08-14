import unittest

from experiment_controller import ExperimentConfig, ExperimentController, ExperimentState


class Harness:
    def __init__(self, config):
        self.actions = []
        self.captures = []
        self.events = []
        self.controller = ExperimentController(
            config,
            move_relative=lambda steps: self.actions.append(("move", steps)),
            resume_move=lambda: self.actions.append(("resume",)),
            hold_motor=lambda: self.actions.append(("hold",)),
            stop_motor=lambda: self.actions.append(("stop",)),
            return_home=lambda: self.actions.append(("home",)),
            capture_trap=lambda number: self.captures.append(number),
            log_event=lambda event, details: self.events.append((event, details)),
            request_confirmation=lambda: self.actions.append(("confirm",)),
        )


class ExperimentControllerTests(unittest.TestCase):
    def test_happy_path_requires_stable_detection_and_loss(self):
        harness = Harness(ExperimentConfig(
            advance_steps=100, target_traps=2, max_advances=2,
            stable_seconds=0.5, loss_stable_seconds=0.25, max_hold_seconds=30,
        ))
        controller = harness.controller
        controller.start()
        self.assertEqual(harness.actions[-1], ("move", 100))

        controller.on_detection(1.0, True)
        self.assertEqual(controller.state, ExperimentState.VERIFYING)
        self.assertEqual(harness.actions[-1], ("hold",))
        controller.on_motor_line("OK holding", 1.0)
        controller.on_detection(1.499, True)
        self.assertEqual(harness.captures, [])
        controller.on_detection(1.5, True)
        self.assertEqual(harness.captures, [1])
        self.assertEqual(controller.state, ExperimentState.HOLDING)

        controller.on_detection(2.0, False)
        controller.on_detection(2.249, False)
        self.assertEqual(controller.state, ExperimentState.HOLDING)
        controller.on_detection(2.25, False)
        self.assertEqual(controller.state, ExperimentState.ADVANCING)
        self.assertEqual(controller.advance_count, 2)

        controller.on_detection(3.0, True)
        controller.on_motor_line("OK holding", 3.0)
        controller.on_detection(3.5, True)
        controller.on_detection(4.0, False)
        controller.on_detection(4.25, False)
        self.assertEqual(controller.state, ExperimentState.WAITING_FOR_CONFIRMATION)
        self.assertEqual(harness.captures, [1, 2])
        controller.confirm_rehome()
        self.assertEqual(controller.state, ExperimentState.HOMING)
        controller.on_motor_line("OK home reached")
        self.assertEqual(controller.state, ExperimentState.COMPLETE)

    def test_move_limit_stops_and_requires_confirmation(self):
        harness = Harness(ExperimentConfig(advance_steps=50, target_traps=25, max_advances=2))
        controller = harness.controller
        controller.start()
        controller.on_motor_line("OK move complete")
        self.assertEqual(controller.advance_count, 2)
        controller.on_motor_line("OK move complete")
        self.assertEqual(controller.state, ExperimentState.WAITING_FOR_CONFIRMATION)
        self.assertEqual([action for action in harness.actions if action[0] == "move"], [("move", 50), ("move", 50)])

    def test_false_candidate_resumes_without_consuming_rotation(self):
        harness = Harness(ExperimentConfig(advance_steps=100, target_traps=25, max_advances=25))
        controller = harness.controller
        controller.start()
        controller.on_detection(1.0, True)
        controller.on_detection(1.1, False)
        self.assertEqual(controller.state, ExperimentState.ADVANCING)
        self.assertEqual(controller.advance_count, 1)
        self.assertEqual(harness.actions[-1], ("resume",))

    def test_detection_cannot_confirm_before_hold_acknowledgement(self):
        harness = Harness(ExperimentConfig(stable_seconds=0.5))
        controller = harness.controller
        controller.start()
        controller.on_detection(1.0, True)
        controller.on_detection(10.0, True)
        self.assertEqual(harness.captures, [])
        controller.on_motor_line("OK holding", 10.0)
        controller.on_detection(10.499, True)
        self.assertEqual(harness.captures, [])
        controller.on_detection(10.5, True)
        self.assertEqual(harness.captures, [1])

    def test_timeout_rearms_before_another_capture(self):
        harness = Harness(ExperimentConfig(
            advance_steps=100, target_traps=3, max_advances=3,
            stable_seconds=0.5, loss_stable_seconds=0.25, max_hold_seconds=30,
        ))
        controller = harness.controller
        controller.start()
        controller.on_detection(0.0, True)
        controller.on_motor_line("OK holding", 0.0)
        controller.on_detection(0.5, True)
        controller.tick(30.5)
        self.assertEqual(controller.state, ExperimentState.REARMING)
        self.assertEqual(harness.captures, [1])

        controller.on_detection(31.0, True)
        controller.on_detection(31.5, True)
        self.assertEqual(harness.captures, [1])
        controller.on_detection(32.0, False)
        controller.on_detection(32.25, False)
        self.assertEqual(controller.state, ExperimentState.ADVANCING)

    def test_motor_error_aborts_and_stops(self):
        harness = Harness(ExperimentConfig())
        harness.controller.start()
        harness.controller.on_motor_line("ERR test")
        self.assertEqual(harness.controller.state, ExperimentState.ABORTED)
        self.assertEqual(harness.actions[-1], ("stop",))

    def test_rearm_completion_allows_clear_grace(self):
        harness = Harness(ExperimentConfig(
            advance_steps=100, target_traps=3, max_advances=3,
            stable_seconds=0.5, loss_stable_seconds=0.25, max_hold_seconds=1,
        ))
        controller = harness.controller
        controller.start()
        controller.on_detection(0.0, True)
        controller.on_motor_line("OK holding", 0.0)
        controller.on_detection(0.5, True)
        controller.tick(1.5)
        controller.on_motor_line("OK move complete")
        self.assertEqual(controller.state, ExperimentState.REARM_WAITING_CLEAR)
        controller.on_detection(1.6, False)
        controller.on_detection(1.85, False)
        self.assertEqual(controller.state, ExperimentState.ADVANCING)
        self.assertEqual(controller.advance_count, 3)

    def test_move_write_failure_aborts(self):
        actions = []
        controller = ExperimentController(
            ExperimentConfig(),
            move_relative=lambda _steps: (_ for _ in ()).throw(OSError("write failed")),
            resume_move=lambda: None,
            hold_motor=lambda: None,
            stop_motor=lambda: actions.append("stop"),
            return_home=lambda: None,
            capture_trap=lambda _number: None,
            log_event=lambda _event, _details: None,
            request_confirmation=lambda: None,
        )
        controller.start()
        self.assertEqual(controller.state, ExperimentState.ABORTED)
        self.assertEqual(actions, ["stop"])


if __name__ == "__main__":
    unittest.main()
