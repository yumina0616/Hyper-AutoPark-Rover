"""90° 회전 횟수 자동 수정 테스트.

벽 쪽으로 정해진 횟수(왼쪽 18번)를 다 돈 뒤, 벽 마커의 기울기로 실제로 돈 각도를 계산해
다음 90° 회전부터 쓸 횟수를 고치는지 확인한다.
    예) 18번에 95°(5° 더 돎) → 17번,  18번에 85°(5° 덜 돎) → 19번
    python -m pytest state_machine/test_autopark_turn_learn.py -q
"""

import unittest

try:
    import cv2  # noqa: F401
except ImportError:
    cv2 = None

from state_machine.autopark import AutoParkController, AutoParkPhase

if cv2 is not None:
    from state_machine.test_autopark_look90 import look, step
    from state_machine.test_autopark_realign import marker_at


def turn_in(ctrl, t=10.0):
    """벽 쪽 90° 회전을 시작해서 (마커 없이) 끝까지 돈다. 끝난 시각을 돌려준다."""
    ctrl.phase = AutoParkPhase.ARUCO_ALIGN
    ctrl._enter_look("TURN_IN")
    step(ctrl, t)
    end = ctrl._realign_plan[-1][0]
    out = step(ctrl, end + 0.01)
    assert out.phase == AutoParkPhase.ARUCO_ALIGN, out
    return end + 0.02


def wall_turns(ctrl):
    return sum(1 for s in ctrl._realign_plan if s[1] != 0)


@unittest.skipIf(cv2 is None, "OpenCV 없음")
class TurnLearnTest(unittest.TestCase):
    def run_case(self, turn_right_deg, marker_id=0, lateral=5):
        ctrl = AutoParkController(target_slot=0)
        t = turn_in(ctrl)
        # 벽 기준 기울기: turn_right_deg가 -이면 오른쪽으로 돌아야 직각 = 왼쪽으로 더 돈 것
        look(ctrl, lambda tt: [marker_at(lateral, 450, face_marker=False, turn_right_deg=turn_right_deg,
                                         t=tt, marker_id=marker_id)], t0=t)
        return ctrl

    def test_overturned_5deg_uses_17_next_time(self):
        ctrl = self.run_case(-5)
        self.assertEqual(ctrl.learned_pulses, {-1: 17})
        self.assertIn("18번→17번", ctrl.turn_learn_log[-1])
        self.assertEqual(ctrl._pulses_for_90(-1), 17)
        # 다음 벽 쪽 90° 회전은 17번
        ctrl._enter_look("TURN_IN")
        ctrl.phase = AutoParkPhase.ARUCO_ALIGN
        step(ctrl, 50.0)
        self.assertEqual(wall_turns(ctrl), 17)

    def test_underturned_5deg_uses_19(self):
        ctrl = self.run_case(5)
        self.assertEqual(ctrl.learned_pulses, {-1: 19})

    def test_small_error_keeps_18(self):
        ctrl = self.run_case(-2)
        self.assertEqual(ctrl.learned_pulses, {})
        self.assertIn("18번 유지", ctrl.turn_learn_log[-1])

    def test_big_error_changes_only_one_step(self):
        # 15° 더 돈 것처럼 보여도 잡음일 수 있으니 한 번에 1번만 고친다 (방향 보정 회전은 따로 한다)
        ctrl = self.run_case(-15)
        self.assertEqual(ctrl.learned_pulses, {-1: 17})

    def test_other_marker_on_wall_also_works(self):
        # 목표가 아니어도 같은 벽의 마커면 기울기는 같다
        ctrl = self.run_case(-5, marker_id=3, lateral=30)
        self.assertEqual(ctrl.learned_pulses, {-1: 17})

    def test_learns_once_per_turn_not_after_fix_turn(self):
        # 15° 틀어짐 → 기준 수정 1번 + 방향 보정 회전. 보정 회전 뒤의 관측으로는 다시 고치지 않는다
        ctrl = self.run_case(-15)
        self.assertEqual(len(ctrl.turn_learn_log), 1)
        self.assertIsNone(ctrl._turn_check)

    def test_off_when_disabled(self):
        ctrl = AutoParkController(target_slot=0)
        ctrl.cfg.learn_turn_pulses = False
        t = turn_in(ctrl)
        look(ctrl, lambda tt: [marker_at(5, 450, face_marker=False, turn_right_deg=-5, t=tt)], t0=t)
        self.assertEqual(ctrl.learned_pulses, {})

    def test_no_marker_no_learning(self):
        ctrl = AutoParkController(target_slot=0)
        t = turn_in(ctrl)
        look(ctrl, lambda tt: [], t0=t)
        self.assertEqual(ctrl.learned_pulses, {})
        self.assertEqual(ctrl.turn_learn_log, [])

    def test_learned_value_survives_reset(self):
        ctrl = self.run_case(-5)
        ctrl.reset()
        self.assertEqual(ctrl._pulses_for_90(-1), 17)


if __name__ == "__main__":
    unittest.main()
