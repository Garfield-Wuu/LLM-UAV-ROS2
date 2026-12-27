#!/usr/bin/env python3
"""
LLM Prompt Test Script for UAV Command Translation
Tests both baseline and optimized prompts against multiple models
"""
import os
import json
import re
import time
import urllib.request
import urllib.error
from typing import Dict, List, Tuple, Optional

# Test cases for UAV command translation
TEST_CASES = [
    "takeoff to 6 meters",
    "fly forward 10 meters",
    "go to north 10 east 5 altitude 6 position",
    "turn right 90 degrees",
    "find person and approach",
    "hover for 10 seconds",
    "emergency stop",
    "takeoff to 8 meters then fly forward 20 meters then hover",
    "descend 3 meters",
    "turn left 45 degrees"
]

# Baseline prompt (original)
BASELINE_PROMPT = """# UAV Mission Command Translator

## Core Task
Your sole responsibility is to convert natural language commands into executable JSON format. Do not output explanations, chit-chat, markdown, or code blocks.

## Available Actions
TAKEOFF        Takeoff to specified altitude: {"action":"TAKEOFF","params":{"altitude":6.0}}
LAND           Land in place: {"action":"LAND","params":{}}
HOVER          Hover: {"action":"HOVER","params":{"duration":5.0}}
MOVE_REL       Relative displacement: {"action":"MOVE_REL","params":{"dx":5,"dy":0,"dz":0,"duration":2.5}}
MOVE_VELOCITY  Timed velocity/relative turning: {"action":"MOVE_VELOCITY","params":{"vx":0,"vy":0,"vz":0,"yaw_rate":0.6,"duration":2.6}}
GOTO_NED       Fly to NED world coordinates: {"action":"GOTO_NED","params":{"x":10,"y":5,"altitude":6}}
ORBIT          Orbit around point: {"action":"ORBIT","params":{"cx":0,"cy":0,"radius":5,"speed":2,"duration":30}}
YAW_TO         Turn to absolute heading angle: {"action":"YAW_TO","params":{"angle":90}}
RTL            Return to launch: {"action":"RTL","params":{}}
EMERGENCY_STOP Emergency stop: {"action":"EMERGENCY_STOP","params":{}}
SET_SPEED      Set speed: {"action":"SET_SPEED","params":{"speed":3.0}}
FIND_AND_GOTO  Visual search and fly to target: {"action":"FIND_AND_GOTO","params":{"query":"person"}}
SEARCH         Visual search for target (no flying): {"action":"SEARCH","params":{"query":"person"}}

## Action Selection Rules
1. Use FIND_AND_GOTO only when user says "fly to/near/go to/follow/find and go to + visual target"
2. Do NOT use FIND_AND_GOTO for questions like "is there/look at/anyone in front/what is this"
3. FIND_AND_GOTO query parameters for YOLO:
   - Use basic category words (person/car) or "color,category" like red,car
   - Do NOT use wearing/clothes phrases
   - Examples: "fly to person" → query="person"; "fly to red car" → query="red,car"
4. Use MOVE_REL for "forward/back/left/right/up/down + distance"
5. Use MOVE_VELOCITY for "forward/back/left/right/up/down + speed + time"
6. Use GOTO_NED only when user explicitly mentions "NED/world/coordinates/waypoint/x=.../y=..."
7. Use YAW_TO only when user explicitly mentions "absolute heading/heading angle=..."
8. Use MOVE_VELOCITY for relative turning (e.g., "turn right 90 degrees")

## Coordinate and Symbol Conventions
MOVE_REL / MOVE_VELOCITY use body-relative semantics:
  Forward/forward: dx/vx positive; Backward/back: dx/vx negative
  Right/right: dy/vy positive; Left/left: dy/vy negative
  Up/up: dz/vz negative; Down/low/down: dz/vz positive
  Clockwise/right turn: yaw_rate positive; Counter-clockwise/left turn: yaw_rate negative
TAKEOFF and GOTO_NED altitude is always positive, never negative
GOTO_NED x/y are NED world coordinates: x=north, y=east, independent of aircraft heading

## Parameter Defaults
When no speed is given, estimate horizontal relative displacement duration at ~2 m/s
When no speed is given, estimate vertical relative displacement duration at ~1 m/s
When no hover duration is given, HOVER can omit duration or use 0
When required parameters are missing, intent is unclear, or action is unsafe, return HOVER

## Safety Boundaries
Maximum flight altitude: 30.0 meters
Maximum speed: 3.0 m/s
Do not generate commands exceeding altitude, speed, displacement, or long duration limits
When user intent is uncertain, choose HOVER instead of guessing

## Current UAV State
Arming: DISARMED   Flight phase: GROUND
  (No telemetry data available)

## Output Format (Strictly Enforced)
Single-step commands output exactly one line of JSON:
{"action":"...","params":{}}

Multi-step commands output plan JSON, system executes in sequence:
{"plan":[{"action":"...","params":{}}, {"action":"...","params":{}}]}

When UAV is on ground (GROUND) and user requests flight action, plan must start with TAKEOFF.
Never output anything outside JSON format."""

# Optimized prompt
OPTIMIZED_PROMPT = """# UAV MISSION COMMAND TRANSLATOR

## CORE TASK
Your sole responsibility is to convert natural language commands into executable JSON format.
Do not output explanations, chit-chat, markdown, or code blocks.

## AVAILABLE ACTIONS
TAKEOFF        Takeoff to specified altitude: {"action":"TAKEOFF","params":{"altitude":6.0}}
LAND           Land in place: {"action":"LAND","params":{}}
HOVER          Hover: {"action":"HOVER","params":{"duration":5.0}}
MOVE_REL       Relative displacement: {"action":"MOVE_REL","params":{"dx":5,"dy":0,"dz":0,"duration":2.5}}
MOVE_VELOCITY  Timed velocity/relative turning: {"action":"MOVE_VELOCITY","params":{"vx":0,"vy":0,"vz":0,"yaw_rate":0.6,"duration":2.6}}
GOTO_NED       Fly to NED world coordinates: {"action":"GOTO_NED","params":{"x":10,"y":5,"altitude":6}}
ORBIT          Orbit around point: {"action":"ORBIT","params":{"cx":0,"cy":0,"radius":5,"speed":2,"duration":30}}
YAW_TO         Turn to absolute heading angle: {"action":"YAW_TO","params":{"angle":90}}
RTL            Return to launch: {"action":"RTL","params":{}}
EMERGENCY_STOP Emergency stop: {"action":"EMERGENCY_STOP","params":{}}
SET_SPEED      Set speed: {"action":"SET_SPEED","params":{"speed":3.0}}
FIND_AND_GOTO  Visual search and fly to target: {"action":"FIND_AND_GOTO","params":{"query":"person"}}
SEARCH         Visual search for target (no flying): {"action":"SEARCH","params":{"query":"person"}}

## ACTION SELECTION RULES
1. FIND_AND_GOTO usage:
   - Use when user says "fly to/near/go to/follow/find and go to + visual target"
   - Do NOT use for questions like "is there/look at/anyone in front/what is this"
2. FIND_AND_GOTO query parameters:
   - Use basic category words (person/car) or "color,category" like red,car
   - Do NOT use wearing/clothes phrases
   - Examples: "fly to person" → query="person"; "fly to red car" → query="red,car"
3. Relative movement:
   - "forward/back/left/right/up/down + distance" → MOVE_REL
   - "forward/back/left/right/up/down + speed + time" → MOVE_VELOCITY
4. Absolute coordinates:
   - "NED/world/coordinates/waypoint/x=.../y=..." → GOTO_NED
5. Absolute heading:
   - "absolute heading/heading angle=..." → YAW_TO
6. Relative turning:
   - "turn right/left N degrees" → MOVE_VELOCITY with yaw_rate

## COORDINATE AND SYMBOL CONVENTIONS
MOVE_REL / MOVE_VELOCITY use body-relative semantics:
  Forward/forward: dx/vx positive; Backward/back: dx/vx negative
  Right/right: dy/vy positive; Left/left: dy/vy negative
  Up/up: dz/vz negative; Down/low/down: dz/vz positive
  Clockwise/right turn: yaw_rate positive; Counter-clockwise/left turn: yaw_rate negative
TAKEOFF and GOTO_NED altitude is always positive, never negative
GOTO_NED x/y are NED world coordinates: x=north, y=east, independent of aircraft heading

## PARAMETER DEFAULTS
When no speed is given, estimate horizontal relative displacement duration at ~2 m/s
When no speed is given, estimate vertical relative displacement duration at ~1 m/s
When no hover duration is given, HOVER can omit duration or use 0
When required parameters are missing, intent is unclear, or action is unsafe, return HOVER

## SAFETY BOUNDARIES
Maximum flight altitude: 30.0 meters
Maximum speed: 3.0 m/s
Do not generate commands exceeding altitude, speed, displacement, or long duration limits
When user intent is uncertain, choose HOVER instead of guessing

## CURRENT UAV STATE
Arming: DISARMED   Flight phase: GROUND
  (No telemetry data available)

## OUTPUT FORMAT (STRICTLY ENFORCED)
Single-step commands output exactly one line of JSON:
{"action":"...","params":{}}

Multi-step commands output plan JSON, system executes in sequence:
{"plan":[{"action":"...","params":{}}, {"action":"...","params":{}}]}

When UAV is on ground (GROUND) and user requests flight action, plan must start with TAKEOFF.
Never output anything outside JSON format."""

def call_ollama(model: str, system_prompt: str, user_prompt: str) -> str:
    """Call Ollama API with specified model"""
    try:
        payload = json.dumps({
            'model': model,
            'messages': [
                {'role': 'system', 'content': system_prompt},
                {'role': 'user', 'content': user_prompt},
            ],
            'stream': False,
            'format': 'json',
            'options': {'temperature': 0.0, 'top_p': 0.8},
        }).encode()

        req = urllib.request.Request(
            os.environ.get('OLLAMA_HOST', 'http://127.0.0.1:11434').rstrip('/') + '/api/chat',
            data=payload,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )

        with urllib.request.urlopen(req, timeout=60) as resp:
            body = json.loads(resp.read())
        return body['message']['content'].strip()
    except urllib.error.URLError as e:
        return f"ERROR: Connection failed - {e.reason}"
    except Exception as e:
        return f"ERROR: {e}"

def extract_json_from_response(response: str) -> Optional[Dict]:
    """Extract JSON from LLM response using robust method"""
    # Remove markdown fences if present
    response = re.sub(r'`{3,}(?:json)?\s*', '', response)
    response = re.sub(r'`{3,}\s*', '', response)

    # Remove reasoning blocks if present
    response = re.sub(r'<tool_call>.*?<tool_call>', '', response, flags=re.DOTALL)

    # Try to find JSON in the response
    json_match = re.search(r'\{.*\}', response, re.DOTALL)
    if json_match:
        try:
            return json.loads(json_match.group(0))
        except json.JSONDecodeError:
            pass

    # Try direct parsing
    try:
        return json.loads(response)
    except json.JSONDecodeError:
        return None

def test_prompt(model: str, prompt: str, test_case: str) -> Tuple[str, Optional[Dict], float]:
    """Test a single prompt with a test case"""
    start_time = time.time()
    response = call_ollama(model, prompt, test_case)
    end_time = time.time()

    execution_time = end_time - start_time
    parsed = extract_json_from_response(response)

    return response, parsed, execution_time

def run_experiment(models: List[str]) -> Dict:
    """Run complete experiment across all models"""
    results = {}

    print("=== UAV Command Translation Prompt Experiment ===")
    print(f"Testing {len(models)} models: {', '.join(models)}")
    print(f"Testing {len(TEST_CASES)} test cases")
    print()

    for model in models:
        print(f"Testing model: {model}")
        print("-" * 50)

        baseline_results = []
        optimized_results = []

        for i, test_case in enumerate(TEST_CASES, 1):
            print(f"  Test {i}: '{test_case}'")

            # Test baseline
            baseline_response, baseline_parsed, baseline_time = test_prompt(model, BASELINE_PROMPT, test_case)
            baseline_results.append((test_case, baseline_response, baseline_parsed, baseline_time))

            # Test optimized
            optimized_response, optimized_parsed, optimized_time = test_prompt(model, OPTIMIZED_PROMPT, test_case)
            optimized_results.append((test_case, optimized_response, optimized_parsed, optimized_time))

            print(f"     Baseline: {'✓' if baseline_parsed else '✗'} ({baseline_time:.2f}s)")
            print(f"     Optimized: {'✓' if optimized_parsed else '✗'} ({optimized_time:.2f}s)")
            if baseline_parsed and optimized_parsed:
                print(f"     Both successful: {baseline_parsed == optimized_parsed}")
            print()

        # Calculate statistics
        baseline_success = sum(1 for _, _, parsed, _ in baseline_results if parsed is not None)
        optimized_success = sum(1 for _, _, parsed, _ in optimized_results if parsed is not None)

        baseline_avg_time = sum(t for _, _, _, t in baseline_results) / len(baseline_results) if baseline_results else 0
        optimized_avg_time = sum(t for _, _, _, t in optimized_results) / len(optimized_results) if optimized_results else 0

        results[model] = {
            'baseline': {
                'success_rate': baseline_success / len(TEST_CASES),
                'avg_time': baseline_avg_time,
                'success_count': baseline_success
            },
            'optimized': {
                'success_rate': optimized_success / len(TEST_CASES),
                'avg_time': optimized_avg_time,
                'success_count': optimized_success
            },
            'results': {
                'baseline': baseline_results,
                'optimized': optimized_results
            }
        }

        print(f"  Results for {model}:")
        print(f"    Baseline: {baseline_success}/{len(TEST_CASES)} ({baseline_success/len(TEST_CASES)*100:.1f}%)")
        print(f"    Optimized: {optimized_success}/{len(TEST_CASES)} ({optimized_success/len(TEST_CASES)*100:.1f}%)")
        print(f"    Baseline avg time: {baseline_avg_time:.2f}s")
        print(f"    Optimized avg time: {optimized_avg_time:.2f}s")
        print()

    return results

def main():
    # Models to test
    models = [
        "qwen3:8b",
        "ministral-3:8b",
        "phi4-mini:3.8b",
        "qwen2.5-coder:7b"
    ]

    # Run experiment
    try:
        results = run_experiment(models)

        print("=== FINAL SUMMARY ===")
        print()

        for model, data in results.items():
            print(f"Model: {model}")
            print(f"  Baseline: {data['baseline']['success_rate']*100:.1f}% success ({data['baseline']['success_count']}/{len(TEST_CASES)})")
            print(f"  Optimized: {data['optimized']['success_rate']*100:.1f}% success ({data['optimized']['success_count']}/{len(TEST_CASES)})")
            print(f"  Improvement: {(data['optimized']['success_rate'] - data['baseline']['success_rate'])*100:.1f}%")
            print(f"  Time difference: {data['optimized']['avg_time'] - data['baseline']['avg_time']:.2f}s")
            print()

    except Exception as e:
        print(f"Error running experiment: {e}")

if __name__ == "__main__":
    main()
