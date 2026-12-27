"""Replay sample slots through the project's pure Python intent path. No ROS I/O."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2/src/hw_insight'))

from hw_insight.command_compiler import compile_intent
from hw_insight.consistency_guard import guard_intent
from hw_insight.intent_schema import normalize_intent
from hw_insight.safety_validator import validate_command


def replay(text, slots):
    normalized = normalize_intent(slots)
    intent, corrections = guard_intent(text, normalized)
    candidate, reason = compile_intent(intent)
    command, warnings = validate_command(candidate, max_altitude_m=30, max_speed_ms=3)
    return {
        'text': text, 'sample_slots': slots, 'guarded_intent': intent['intent'],
        'corrections': corrections, 'compiler': reason,
        'warnings': warnings, 'command_before_dispatch': command,
    }


if __name__ == '__main__':
    visual = {'intent': 'visual_goto', 'query': 'car', 'should_move': True}
    ambiguous = {'intent': 'relative_move', 'direction': 'forward', 'needs_clarification': True}
    for text, slots in [('前面有车吗', visual), ('飞到那辆车旁边', visual), ('往那边挪一下', ambiguous)]:
        print(json.dumps(replay(text, slots), ensure_ascii=False, indent=2))
