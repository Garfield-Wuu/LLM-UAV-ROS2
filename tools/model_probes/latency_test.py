#!/usr/bin/env python3
"""
qwen3-coder:30b 无人机场景时延测试脚本
测试维度：
  1. TCP 连接延迟
  2. 冷启动 vs 热推理延迟
  3. 短/中/长 prompt 推理延迟
  4. 无人机指令生成（实际业务场景）多轮统计
  5. Token 吞吐量 (tokens/s)
  6. 并发感知（顺序多次请求的抖动情况）
"""

import os
import json
import time
import socket
import statistics
import sys
from datetime import datetime

try:
    import urllib.request
    import urllib.error
except ImportError:
    pass

BASE_URL = os.environ.get('OLLAMA_HOST', 'http://127.0.0.1:11434').rstrip('/')
MODEL = "qwen3-coder:30b"
API_KEY = os.environ.get('OLLAMA_API_KEY', 'ollama')

CYAN  = "\033[96m"
GREEN = "\033[92m"
YELLOW= "\033[93m"
RED   = "\033[91m"
BOLD  = "\033[1m"
RESET = "\033[0m"

def sep(title=""):
    w = 60
    if title:
        pad = (w - len(title) - 2) // 2
        print(f"\n{BOLD}{'─'*pad} {title} {'─'*pad}{RESET}")
    else:
        print(f"{'─'*w}")

def ok(msg):  print(f"  {GREEN}✓{RESET} {msg}")
def warn(msg):print(f"  {YELLOW}⚠{RESET} {msg}")
def err(msg): print(f"  {RED}✗{RESET} {msg}")
def info(msg):print(f"  {CYAN}·{RESET} {msg}")

# ─────────────────────────────────────────────
# 工具：原生 HTTP POST（避免依赖 requests）
# ─────────────────────────────────────────────
def post_messages(messages, system=None, max_tokens=512, timeout=90):
    """发送 Anthropic 兼容请求，返回 (响应字典, 耗时秒)"""
    payload = {
        "model": MODEL,
        "max_tokens": max_tokens,
        "messages": messages,
    }
    if system:
        payload["system"] = system

    data = json.dumps(payload).encode("utf-8")
    url = f"{BASE_URL}/v1/messages"

    req = urllib.request.Request(
        url,
        data=data,
        headers={
            "Content-Type": "application/json",
            "x-api-key": API_KEY,
            "anthropic-version": "2023-06-01",
        },
        method="POST",
    )

    t0 = time.perf_counter()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            body = resp.read().decode("utf-8")
        elapsed = time.perf_counter() - t0
        return json.loads(body), elapsed
    except urllib.error.URLError as e:
        elapsed = time.perf_counter() - t0
        return {"error": str(e)}, elapsed
    except Exception as e:
        elapsed = time.perf_counter() - t0
        return {"error": str(e)}, elapsed

def extract_text(resp):
    try:
        return resp["content"][0]["text"]
    except Exception:
        return ""

def extract_tokens(resp):
    usage = resp.get("usage", {})
    return usage.get("input_tokens", 0), usage.get("output_tokens", 0)

# ─────────────────────────────────────────────
# 测试 0：TCP 连接延迟
# ─────────────────────────────────────────────
def test_tcp_latency(host, port, rounds=5):
    sep("测试 0：TCP 连接延迟")
    times = []
    for i in range(rounds):
        t0 = time.perf_counter()
        try:
            s = socket.create_connection((host, port), timeout=5)
            s.close()
            t = (time.perf_counter() - t0) * 1000
            times.append(t)
            info(f"第 {i+1} 次：{t:.1f} ms")
        except Exception as e:
            err(f"第 {i+1} 次失败：{e}")
    if times:
        ok(f"TCP 延迟  avg={statistics.mean(times):.1f}ms  "
           f"min={min(times):.1f}ms  max={max(times):.1f}ms")
    return times

# ─────────────────────────────────────────────
# 测试 1：冷启动 vs 热推理
# ─────────────────────────────────────────────
def test_cold_warm():
    sep("测试 1：首次请求（冷）vs 后续请求（热）")
    msg = [{"role": "user", "content": "只回复 OK"}]
    results = []
    for i in range(3):
        label = "冷启动" if i == 0 else f"热推理{i}"
        resp, t = post_messages(msg, max_tokens=10)
        text = extract_text(resp)
        in_tok, out_tok = extract_tokens(resp)
        status = "✓" if "ok" in text.lower() or "OK" in text else "?"
        info(f"{label}：{t*1000:.0f} ms  输出='{text.strip()[:30]}'  "
             f"tokens(in={in_tok},out={out_tok})  {status}")
        results.append(t)
    return results

# ─────────────────────────────────────────────
# 测试 2：不同 prompt 规模的推理延迟
# ─────────────────────────────────────────────
PROMPTS = {
    "极短（~10 token）": "只回复 OK",
    "短（~50 token）": (
        "无人机当前位置 (0,0,0)，电量 100%。"
        "任务：起飞到 20 米高度后悬停。只回复 JSON，格式：{\"action\":\"TAKEOFF\",\"params\":{\"height\":20}}"
    ),
    "中（~150 token）": (
        "你是无人机任务规划器。动作白名单：TAKEOFF、LAND、MOVE_TO、STAY、RETURN_HOME、ABORT。"
        "输出严格 JSON，字段：thought、plan（动作列表）、is_safe。"
        "无人机当前位置 (0,0,0)，电量 85%，风速 3m/s。"
        "任务：起飞到 20 米，飞到 (100, 50, 20)，巡检后返航。"
    ),
    "长（~300 token）": (
        "你是无人机任务规划器。动作白名单：TAKEOFF、LAND、MOVE_TO、STAY、RETURN_HOME、ABORT。"
        "输出严格 JSON，字段：thought、plan（动作列表）、is_safe。每个动作包含 action 和 params 字段。"
        "当前状态：位置 (0,0,0)，速度 (0,0,0)，电量 72%，GPS 精度良好，风速 5m/s 东北方向，"
        "禁飞区：x>200 或 y>200，高度上限 120 米。"
        "任务：对以下 3 个巡检点依次巡检，每点悬停 15 秒：\n"
        "  点A：(50, 30, 30)\n  点B：(100, 80, 40)\n  点C：(150, 60, 35)\n"
        "巡检完成后返回原点降落。若电量低于 20% 立即触发 RETURN_HOME。"
        "请详细分析路径安全性，确认所有点均在禁飞区外，最后给出完整任务计划。"
    ),
}

def test_prompt_sizes():
    sep("测试 2：不同 prompt 规模推理延迟")
    results = {}
    for label, prompt in PROMPTS.items():
        msg = [{"role": "user", "content": prompt}]
        resp, t = post_messages(msg, max_tokens=512)
        in_tok, out_tok = extract_tokens(resp)
        has_err = "error" in resp
        tps = out_tok / t if t > 0 and out_tok > 0 else 0
        results[label] = {"latency": t, "in": in_tok, "out": out_tok, "tps": tps}
        status = err if has_err else ok
        fn = warn if t > 30 else (ok if t < 15 else info)
        fn(f"{label}: {t*1000:.0f} ms  in={in_tok} out={out_tok} tok  速率={tps:.1f} tok/s")
    return results

# ─────────────────────────────────────────────
# 测试 3：无人机指令生成多轮统计（核心场景）
# ─────────────────────────────────────────────
UAV_SYSTEM_PROMPT = """你是无人机任务规划器。根据用户输入输出严格的 JSON 格式任务计划。
动作白名单：TAKEOFF、LAND、MOVE_TO、STAY、RETURN_HOME、ABORT。
输出字段必须包含：thought（简短推理）、plan（动作列表）、is_safe（布尔值）。
每个动作包含：action、params（字典）。只输出 JSON，不要有任何额外文字。"""

UAV_SCENARIOS = [
    ("简单起降", "无人机位置(0,0,0)，电量100%。任务：起飞20米，悬停5秒，降落。"),
    ("定点巡检", "无人机位置(0,0,0)，电量90%。飞到(80,60,25)，悬停10秒后返航。"),
    ("低电返航", "无人机位置(50,30,20)，电量18%。立即返回原点降落。"),
    ("多点任务", "无人机位置(0,0,0)，电量95%。依次到(40,0,20)、(40,40,20)、(0,40,20)后返航。"),
    ("安全中止", "无人机位置(30,20,15)，检测到紧急状态，立刻就地中止任务。"),
]

def test_uav_scenarios(rounds=3):
    sep("测试 3：无人机指令生成多轮统计（核心业务场景）")
    all_latencies = []
    scenario_results = []

    for scene_name, scene_prompt in UAV_SCENARIOS:
        times = []
        valid = 0
        whitelist = {"TAKEOFF","LAND","MOVE_TO","STAY","RETURN_HOME","ABORT"}

        for r in range(rounds):
            msg = [{"role": "user", "content": scene_prompt}]
            resp, t = post_messages(msg, system=UAV_SYSTEM_PROMPT, max_tokens=512)
            times.append(t)
            all_latencies.append(t)

            text = extract_text(resp)
            try:
                parsed = json.loads(text)
                has_required = all(k in parsed for k in ["thought","plan","is_safe"])
                actions_ok = all(s["action"] in whitelist for s in parsed.get("plan", []))
                if has_required and actions_ok:
                    valid += 1
            except Exception:
                pass

        avg_ms = statistics.mean(times) * 1000
        min_ms = min(times) * 1000
        max_ms = max(times) * 1000
        validity = f"{valid}/{rounds}"

        level = RED if avg_ms > 20000 else (YELLOW if avg_ms > 10000 else GREEN)
        print(f"  {level}▸{RESET} [{scene_name}]  "
              f"avg={avg_ms:.0f}ms  min={min_ms:.0f}ms  max={max_ms:.0f}ms  "
              f"有效率={validity}")
        scenario_results.append((scene_name, times, valid))

    return all_latencies, scenario_results

# ─────────────────────────────────────────────
# 测试 4：连续请求抖动（模拟任务队列）
# ─────────────────────────────────────────────
def test_jitter(rounds=6):
    sep("测试 4：连续请求延迟抖动（模拟任务队列）")
    msg = [{"role": "user", "content": "无人机位置(0,0,0)，电量80%，起飞到15米后悬停。只回复JSON。"}]
    times = []
    for i in range(rounds):
        resp, t = post_messages(msg, system=UAV_SYSTEM_PROMPT, max_tokens=256)
        times.append(t)
        in_tok, out_tok = extract_tokens(resp)
        bar = "█" * min(int(t * 2), 30)
        info(f"第{i+1:2d}次: {t*1000:6.0f} ms  {bar}  out={out_tok}tok")
        time.sleep(0.3)

    if len(times) > 1:
        stdev_ms = statistics.stdev(times) * 1000
        cv = stdev_ms / (statistics.mean(times) * 1000) * 100
        ok(f"标准差={stdev_ms:.0f}ms  变异系数={cv:.1f}%  "
           f"({'稳定' if cv < 20 else '抖动较大'})")
    return times

# ─────────────────────────────────────────────
# 汇总报告
# ─────────────────────────────────────────────
def print_summary(tcp_times, cold_warm, prompt_results, uav_latencies, jitter_times):
    sep("最终汇总报告")
    print(f"\n  测试时间：{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    print(f"  模型：{MODEL}  服务：{BASE_URL}\n")

    # TCP
    if tcp_times:
        print(f"  {'TCP 连接延迟':<20} avg={statistics.mean(tcp_times):.1f}ms")

    # 冷热
    if len(cold_warm) >= 2:
        print(f"  {'冷启动延迟':<20} {cold_warm[0]*1000:.0f}ms")
        warm = cold_warm[1:]
        print(f"  {'热推理延迟':<20} avg={statistics.mean(warm)*1000:.0f}ms")

    # UAV 核心场景
    if uav_latencies:
        sorted_lat = sorted(uav_latencies)
        n = len(sorted_lat)
        p50 = sorted_lat[n // 2] * 1000
        p95 = sorted_lat[int(n * 0.95)] * 1000
        p99 = sorted_lat[min(int(n * 0.99), n-1)] * 1000
        avg  = statistics.mean(uav_latencies) * 1000
        print(f"\n  {'UAV 指令生成（多轮）'}")
        print(f"    avg={avg:.0f}ms  p50={p50:.0f}ms  p95={p95:.0f}ms  p99={p99:.0f}ms")
        print(f"    min={min(sorted_lat)*1000:.0f}ms  max={max(sorted_lat)*1000:.0f}ms")

    # 抖动
    if jitter_times:
        stdev = statistics.stdev(jitter_times) * 1000 if len(jitter_times) > 1 else 0
        print(f"\n  {'连续请求抖动':<20} stdev={stdev:.0f}ms")

    # 无人机实时性判断
    sep("无人机实时性适用性评估")
    if uav_latencies:
        avg_s = statistics.mean(uav_latencies)
        p95_s = sorted(uav_latencies)[int(len(uav_latencies) * 0.95)]
        print()
        if avg_s < 5:
            print(f"  {GREEN}● 优秀{RESET}  avg<5s，适合高频任务重规划（障碍物动态规避等）")
        elif avg_s < 10:
            print(f"  {GREEN}● 良好{RESET}  avg<10s，适合中频任务规划（正常飞行任务序列）")
        elif avg_s < 20:
            print(f"  {YELLOW}● 可用{RESET}  avg<20s，适合低频离线规划，不适合实时响应")
        else:
            print(f"  {RED}● 偏慢{RESET}  avg>20s，建议缓存常见指令或切换更快的模型/量化版本")

        print()
        REALTIME_THRESHOLD = 3.0   # 实时控制
        TASK_THRESHOLD     = 10.0  # 任务规划
        OFFLINE_THRESHOLD  = 30.0  # 离线场景
        checks = [
            ("实时障碍物规避（<3s）",  avg_s < REALTIME_THRESHOLD),
            ("在线任务规划（<10s）",    avg_s < TASK_THRESHOLD),
            ("任务启动前预规划（<30s）",avg_s < OFFLINE_THRESHOLD),
        ]
        for desc, passed in checks:
            symbol = f"{GREEN}✓{RESET}" if passed else f"{RED}✗{RESET}"
            print(f"    {symbol}  {desc}")

        print(f"\n  建议：")
        if avg_s < 10:
            print(f"    · 可直接用于 llm_client.py 在线规划，当前链路满足需求")
            print(f"    · 建议在 LLM 调用前后加时间戳日志，便于追踪实际闭环延迟")
        if avg_s >= 10:
            print(f"    · 考虑将常见场景（起飞、返航、悬停）预缓存为固定指令跳过 LLM")
            print(f"    · 或切换 qwen2.5:7b / mistral:7b 先保证实时性，再逐步升级模型")
        if p95_s > avg_s * 1.5:
            print(f"    · P95 抖动较大，建议加超时熔断（设 timeout={int(p95_s)+5}s）防止任务卡死")

    sep()
    print()

# ─────────────────────────────────────────────
# main
# ─────────────────────────────────────────────
def main():
    print(f"\n{BOLD}{'='*60}{RESET}")
    print(f"{BOLD}  qwen3-coder:30b 无人机场景时延完整测试{RESET}")
    print(f"{BOLD}{'='*60}{RESET}\n")
    print(f"  服务地址：{BASE_URL}")
    print(f"  目标模型：{MODEL}")
    print(f"  测试时间：{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")

    from urllib.parse import urlsplit
    server = urlsplit(BASE_URL)
    tcp_times = test_tcp_latency(server.hostname, server.port or (443 if server.scheme == 'https' else 80), rounds=5)
    cold_warm    = test_cold_warm()
    prompt_res   = test_prompt_sizes()
    uav_lat, _   = test_uav_scenarios(rounds=3)
    jitter_times = test_jitter(rounds=6)

    print_summary(tcp_times, cold_warm, prompt_res, uav_lat, jitter_times)

if __name__ == "__main__":
    main()
