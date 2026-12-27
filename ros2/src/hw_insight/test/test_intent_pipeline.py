"""Offline checks for the single-step intent path, without ROS or inference."""

import unittest

from hw_insight.command_compiler import compile_intent
from hw_insight.consistency_guard import guard_intent
from hw_insight.intent_schema import normalize_intent
from hw_insight.safety_validator import validate_command


HOVER = {'action': 'HOVER', 'params': {}}
LIMITS = {'max_altitude_m': 30.0, 'max_speed_ms': 3.0}


def pipeline(text, **slots):
    intent, _ = guard_intent(text, normalize_intent(slots))
    command, _ = compile_intent(intent)
    result, _ = validate_command(command, **LIMITS)
    return result


class TestIntentPipeline(unittest.TestCase):
    def test_move_with_numeric_string_and_corrected_direction(self):
        result = pipeline('向左飞 3 米', intent='relative_move', direction='right',
                          distance_m='3', should_move=True)
        self.assertEqual(result, {
            'action': 'MOVE_REL',
            'params': {'dx': 0.0, 'dy': -3.0, 'dz': 0.0, 'duration': 1.5},
        })

    def test_omitted_altitude_and_clamp(self):
        for slots in ({}, {'altitude_m': None}, {'altitude_m': 'null'}):
            self.assertEqual(pipeline('起飞', intent='takeoff', **slots),
                             {'action': 'TAKEOFF', 'params': {'altitude': 6.0}})
        self.assertEqual(pipeline('起飞', intent='takeoff', altitude_m=90),
                         {'action': 'TAKEOFF', 'params': {'altitude': 30.0}})

    def test_observe_and_approach_are_distinct(self):
        slots = {'intent': 'visual_goto', 'query': 'person', 'should_move': True}
        self.assertEqual(pipeline('前面有人吗', **slots),
                         {'action': 'SEARCH', 'params': {'query': 'person'}})
        self.assertEqual(pipeline('飞到那个人旁边', **slots),
                         {'action': 'FIND_AND_GOTO', 'params': {'query': 'person'}})

    def test_observation_question_with_car(self):
        slots = {'intent': 'visual_goto', 'query': 'car', 'should_move': True}
        for text in ('前面有车吗', '看一下前面有没有车', '前面的车看到吗'):
            with self.subTest(text=text):
                self.assertEqual(pipeline(text, **slots)['action'], 'SEARCH')
        self.assertEqual(pipeline('飞到那辆车旁边', **slots)['action'], 'FIND_AND_GOTO')

    def test_unsupported_or_vague_request(self):
        self.assertEqual(pipeline('?', intent='not_in_schema'), HOVER)
        self.assertEqual(pipeline('去那边', intent='relative_move', direction='forward'),
                         HOVER)

    def test_clarification_overrides_otherwise_valid_move(self):
        for flag in (True, 'true'):
            self.assertEqual(pipeline('前进', intent='relative_move', direction='forward',
                                      needs_clarification=flag, should_move=True), HOVER)

    def test_invalid_slots_do_not_trigger_default_motion(self):
        for value in ('fast', 'NaN', float('nan'), '1e999', float('-inf'),
                      10 ** 400, True, [], {}):
            with self.subTest(value=value):
                self.assertEqual(pipeline('起飞', intent='takeoff', altitude_m=value), HOVER)
                self.assertEqual(pipeline('前进', intent='relative_move', direction='forward',
                                          distance_m=value), HOVER)
                self.assertEqual(pipeline('左转', intent='relative_turn', turn_direction='left',
                                          angle_deg=value), HOVER)

    def test_validator_rejects_bad_values_before_clamping(self):
        for action, params in (
            ('TAKEOFF', {'altitude': float('nan')}),
            ('SET_SPEED', {'speed': float('inf')}),
            ('MOVE_REL', {'dx': 1, 'dy': 'oops'}),
            ('MOVE_VELOCITY', {'vx': 'nan'}),
            ('MOVE_VELOCITY', {'vx': 1, 'duration': False}),
        ):
            with self.subTest(action=action, params=params):
                cmd, warnings = validate_command({'action': action, 'params': params}, **LIMITS)
                self.assertEqual(cmd, HOVER)
                self.assertTrue(warnings)


if __name__ == '__main__':
    unittest.main()
