#!/usr/bin/env python3
import os
import json
import urllib.request
import urllib.error
import time
import re

# 测试用例
test_cases = [
    "takeoff to 6 meters",
    "fly forward 10 meters",
    "go to north 10 east 5 altitude 6 position",
    "turn right 90 degrees",
    "find person and approach"
]

# 优化后的提示词
optimized_prompt = """# UAV MISSION COMMAND TRANSLATOR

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

def call_remote_ollama(model, prompt_text):
    """Call remote Ollama service"""
    try:
        payload = json.dumps({
            'model': model,
            'messages': [
                {'role': 'system', 'content': optimized_prompt},
                {'role': 'user', 'content': prompt_text},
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
    except Exception as e:
        return f"ERROR: {e}"

def extract_json(response):
    """Extract JSON from response"""
    # Remove markdown fences and reasoning blocks
    response = re.sub(r'`{3,}(?:json)?\s*', '', response)
    response = re.sub(r'`{3,}\s*', '', response)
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

def main():
    models = ["qwen3:8b", "ministral-3:8b", "phi4-mini:3.8b", "qwen2.5-coder:7b"]

    print("=== Remote Ollama Prompt Test ===")
    print(f"Testing models: {models}")
    print()

    for model in models:
        print(f"Testing model: {model}")
        print("-" * 40)

        success_count = 0
        total_time = 0

        for i, test_case in enumerate(test_cases, 1):
            print(f"  {i}. '{test_case}'")

            start_time = time.time()
            response = call_remote_ollama(model, test_case)
            end_time = time.time()

            execution_time = end_time - start_time
            total_time += execution_time

            parsed = extract_json(response)

            if parsed:
                print(f"     ✓ Success: {parsed}")
                success_count += 1
            else:
                print(f"     ✗ Failed: {response[:100]}...")

            print(f"     Time: {execution_time:.2f}s")
            print()

        success_rate = success_count / len(test_cases) * 100
        avg_time = total_time / len(test_cases)
        print(f"  Results: {success_count}/{len(test_cases)} ({success_rate:.1f}%) success rate")
        print(f"  Average time: {avg_time:.2f}s")
        print()

if __name__ == "__main__":
    main()
