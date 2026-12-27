#!/usr/bin/env python3
"""
Groq API vs 本地 qwen3-coder:30b 时延对比测试
覆盖：极短/短/中/无人机指令生成（5场景×3轮）/ 连续抖动
"""

import os
import json
import time
import statistics
import ssl
import urllib.request
import urllib.error
from datetime import datetime

# ── 配置 ──────────────────────────────────────────────
OLLAMA_BASE  = os.environ.get('OLLAMA_HOST', 'http://127.0.0.1:11434').rstrip('/')
OLLAMA_MODEL = "qwen3-coder:30b"
OLLAMA_KEY = os.environ.get('OLLAMA_API_KEY', 'ollama')

GROQ_BASE    = "https://api.groq.com/openai/v1"
GROQ_MODEL   = "llama-3.3-70b-versatile"
GROQ_KEY = os.environ.get('GROQ_API_KEY', '')

# ── 颜色 ──────────────────────────────────────────────
CYAN   = "\033[96m"
GREEN  = "\033[92m"
YELLOW = "\033[93m"
RED    = "\033[91m"
BLUE   = "\033[94m"
BOLD   = "\033[1m"
DIM    = "\033[2m"
RESET  = "\033[0m"

def sep(title=""):
    w = 66
    if title:
        pad = (w - len(title) - 2) // 2
        print(f"\n{BOLD}{'─'*pad} {title} {'─'*(w-pad-len(title)-2)}{RESET}")
    else:
        print("─" * w)

def bar_chart(val_ms, max_ms=8000, width=30):
    filled = int(min(val_ms / max_ms, 1.0) * width)
    return "█" * filled + "░" * (width - filled)

# ── HTTP 通用 POST ──────────────────────────────────────
def _post(url, headers, payload, timeout=60):
    data = json.dumps(payload).encode("utf-8")
    req  = urllib.request.Request(url, data=data, headers=headers, method="POST")
    ctx  = ssl.create_default_context()
    t0   = time.perf_counter()
    try:
        with urllib.request.urlopen(req, timeout=timeout, context=ctx) as r:
            body = r.read().decode("utf-8")
        return json.loads(body), time.perf_counter() - t0
    except Exception as e:
        return {"error": str(e)}, time.perf_counter() - t0

# ── Ollama / Anthropic 兼容接口 ─────────────────────────
def call_ollama(messages, system=None, max_tokens=512):
    payload = {"model": OLLAMA_MODEL, "max_tokens": max_tokens, "messages": messages}
    if system:
        payload["system"] = system
    headers = {
        "Content-Type": "application/json",
        "x-api-key": OLLAMA_KEY,
        "anthropic-version": "2023-06-01",
    }
    return _post(f"{OLLAMA_BASE}/v1/messages", headers, payload)

def ollama_text(resp):
    try:    return resp["content"][0]["text"]
    except: return ""

def ollama_tokens(resp):
    u = resp.get("usage", {})
    return u.get("input_tokens", 0), u.get("output_tokens", 0)

# ── Groq / OpenAI 兼容接口 ─────────────────────────────
def call_groq(messages, system=None, max_tokens=512):
    msgs = []
    if system:
        msgs.append({"role": "system", "content": system})
    msgs.extend(messages)
    payload = {"model": GROQ_MODEL, "max_tokens": max_tokens, "messages": msgs}
    headers = {
        "Content-Type": "application/json",
        "Authorization": f"Bearer {GROQ_KEY}",
    }
    return _post(f"{GROQ_BASE}/chat/completions", headers, payload)

def groq_text(resp):
    try:    return resp["choices"][0]["message"]["content"]
    except: return ""

def groq_tokens(resp):
    u = resp.get("usage", {})
    return u.get("prompt_tokens", 0), u.get("completion_tokens", 0)

# ── 场景定义 ───────────────────────────────────────────
UAV_SYSTEM = (
    "你是无人机任务规划器。根据用户输入输出严格的 JSON 格式任务计划。\n"
    "动作白名单：TAKEOFF、LAND、MOVE_TO、STAY、RETURN_HOME、ABORT。\n"
    "输出字段必须包含：thought（简短推理）、plan（动作列表）、is_safe（布尔值）。\n"
    "每个动作包含：action、params（字典）。只输出 JSON，不要任何额外文字。"
)

PROMPTS = [
    ("极短",  "只回复 OK",                                          10,  None),
    ("短",    "无人机位置(0,0,0)，电量100%，起飞20米后悬停，只回复JSON。",    256, UAV_SYSTEM),
    ("中",    "无人机位置(0,0,0)，电量90%。飞到(80,60,25)，悬停10秒后返航。", 512, UAV_SYSTEM),
]

UAV_SCENARIOS = [
    ("简单起降",  "无人机位置(0,0,0)，电量100%。任务：起飞20米，悬停5秒，降落。"),
    ("定点巡检",  "无人机位置(0,0,0)，电量90%。飞到(80,60,25)，悬停10秒后返航。"),
    ("低电返航",  "无人机位置(50,30,20)，电量18%。立即返回原点降落。"),
    ("多点任务",  "无人机位置(0,0,0)，电量95%。依次到(40,0,20)、(40,40,20)、(0,40,20)后返航。"),
    ("安全中止",  "无人机位置(30,20,15)，检测到紧急状态，立刻就地中止任务。"),
]
WHITELIST = {"TAKEOFF","LAND","MOVE_TO","STAY","RETURN_HOME","ABORT"}

def validate_plan(text):
    try:
        d = json.loads(text)
        ok = all(k in d for k in ["thought","plan","is_safe"])
        ok = ok and all(s["action"] in WHITELIST for s in d.get("plan",[]))
        return ok
    except:
        return False

# ── 单次对比测试（显示双列） ────────────────────────────
def run_pair(label, messages, system=None, max_tokens=512, rounds=3):
    """对同一 prompt 分别测 Ollama 和 Groq，返回各自时延列表"""
    o_times, g_times = [], []
    o_valid, g_valid = 0, 0

    for r in range(rounds):
        o_resp, o_t = call_ollama(messages, system, max_tokens)
        g_resp, g_t = call_groq(messages, system, max_tokens)
        o_times.append(o_t); g_times.append(g_t)

        o_txt = ollama_text(o_resp); g_txt = groq_text(g_resp)
        if system == UAV_SYSTEM:
            if validate_plan(o_txt): o_valid += 1
            if validate_plan(g_txt): g_valid += 1
        else:
            if o_txt.strip(): o_valid += 1
            if g_txt.strip(): g_valid += 1

    o_avg = statistics.mean(o_times)*1000
    g_avg = statistics.mean(g_times)*1000
    winner = f"{GREEN}本地{RESET}" if o_avg < g_avg else f"{BLUE}Groq{RESET}"
    ratio = g_avg / o_avg if o_avg > 0 else 1

    print(f"\n  {BOLD}[{label}]{RESET}")
    print(f"    {'本地 Ollama':<12} avg={o_avg:6.0f}ms  "
          f"min={min(o_times)*1000:.0f}ms  max={max(o_times)*1000:.0f}ms  "
          f"有效={o_valid}/{rounds}")
    print(f"    {'Groq API':<12} avg={g_avg:6.0f}ms  "
          f"min={min(g_times)*1000:.0f}ms  max={max(g_times)*1000:.0f}ms  "
          f"有效={g_valid}/{rounds}")
    print(f"    {'胜者':<12} {winner}  (速度比 {ratio:.1f}x)")
    return o_times, g_times

# ── 抖动对比 ────────────────────────────────────────────
def run_jitter(rounds=5):
    sep("测试 4：连续请求延迟抖动对比")
    msg = [{"role":"user","content":"无人机位置(0,0,0)，电量80%，起飞15米后悬停。只回复JSON。"}]
    o_times, g_times = [], []
    print(f"\n  {'轮次':<6} {'本地 Ollama':>12}  {'Groq API':>12}")
    print(f"  {'─'*42}")
    for i in range(rounds):
        o_resp, o_t = call_ollama(msg, UAV_SYSTEM, 256)
        g_resp, g_t = call_groq(msg, UAV_SYSTEM, 256)
        o_times.append(o_t); g_times.append(g_t)
        o_bar = bar_chart(o_t*1000, 5000, 15)
        g_bar = bar_chart(g_t*1000, 5000, 15)
        print(f"  第{i+1}次   {o_t*1000:8.0f}ms {o_bar}   {g_t*1000:8.0f}ms {g_bar}")
        time.sleep(0.2)

    print()
    for label, times in [("本地 Ollama", o_times), ("Groq API", g_times)]:
        std = statistics.stdev(times)*1000 if len(times)>1 else 0
        cv  = std / (statistics.mean(times)*1000) * 100
        stab = "稳定" if cv < 20 else "抖动"
        print(f"  {label:<12}  stdev={std:.0f}ms  变异系数={cv:.1f}%  ({stab})")
    return o_times, g_times

# ── 最终汇总 ─────────────────────────────────────────────
def print_final(all_o, all_g, scenario_o, scenario_g):
    sep("综合对比汇总")
    rows = [
        ("本地 Ollama (qwen3-coder:30b)", all_o, GREEN),
        ("Groq API    (llama-3.3-70b)",   all_g, BLUE),
    ]
    print(f"\n  {'模型':<34} {'avg':>7}  {'p50':>7}  {'p95':>7}  {'min':>7}  {'max':>7}")
    print(f"  {'─'*72}")
    for name, times, color in rows:
        s = sorted(times)
        n = len(s)
        avg = statistics.mean(times)*1000
        p50 = s[n//2]*1000
        p95 = s[int(n*0.95)]*1000
        mn  = min(times)*1000
        mx  = max(times)*1000
        print(f"  {color}{name:<34}{RESET} "
              f"{avg:>6.0f}ms {p50:>6.0f}ms {p95:>6.0f}ms {mn:>6.0f}ms {mx:>6.0f}ms")

    # 逐场景对比
    sep("UAV 场景逐项对比")
    print(f"\n  {'场景':<12} {'本地avg':>9}  {'Groq avg':>9}  {'胜者':<10}  {'倍数':>6}")
    print(f"  {'─'*56}")
    for (name, o_list), (_, g_list) in zip(scenario_o, scenario_g):
        o_avg = statistics.mean(o_list)*1000
        g_avg = statistics.mean(g_list)*1000
        if o_avg < g_avg:
            winner = f"{GREEN}本地{RESET}"; ratio = g_avg/o_avg
        else:
            winner = f"{BLUE}Groq{RESET}"; ratio = o_avg/g_avg
        print(f"  {name:<12} {o_avg:>7.0f}ms  {g_avg:>7.0f}ms  {winner:<10}  {ratio:>5.1f}x")

    # 适用性建议
    sep("无人机场景适用性建议")
    o_avg = statistics.mean(scenario_o[0][1]+scenario_o[1][1]+scenario_o[2][1]
                            +scenario_o[3][1]+scenario_o[4][1])*1000 \
            if len(scenario_o)==5 else statistics.mean(all_o)*1000
    g_avg = statistics.mean(scenario_g[0][1]+scenario_g[1][1]+scenario_g[2][1]
                            +scenario_g[3][1]+scenario_g[4][1])*1000 \
            if len(scenario_g)==5 else statistics.mean(all_g)*1000

    print()
    for label, avg, color in [("本地 Ollama", o_avg, GREEN), ("Groq API", g_avg, BLUE)]:
        if avg < 1000:
            level = f"{color}● 极快{RESET}  (<1s) 支持实时动态重规划"
        elif avg < 3000:
            level = f"{color}● 优秀{RESET}  (<3s) 支持实时障碍物规避"
        elif avg < 10000:
            level = f"{color}● 良好{RESET}  (<10s) 在线任务规划"
        else:
            level = f"{RED}● 偏慢{RESET}  (>10s) 仅适合离线预规划"
        print(f"  {label:<16}  avg={avg:.0f}ms  {level}")

    print(f"\n  综合推荐：")
    if o_avg < g_avg:
        print(f"  {GREEN}→ 本地 Ollama 更快（快 {g_avg/o_avg:.1f}x），且无需公网，推荐作为主力推理引擎{RESET}")
        print(f"  {DIM}  Groq 可作备用（网络不可控时 fallback）{RESET}")
    else:
        diff = o_avg/g_avg
        print(f"  {BLUE}→ Groq API 更快（快 {diff:.1f}x）{RESET}")
        if g_avg < 3000:
            print(f"  {DIM}  Groq 满足实时性要求，推荐作为在线任务规划主力{RESET}")
        print(f"  {DIM}  本地 Ollama 可作离线/断网备用{RESET}")

    sep()
    print()

# ── 主流程 ────────────────────────────────────────────
def main():
    if not GROQ_KEY:
        raise SystemExit('Set GROQ_API_KEY to run the cloud comparison.')
    print(f"\n{BOLD}{'='*66}{RESET}")
    print(f"{BOLD}  Groq API vs 本地 Ollama 时延对比测试{RESET}")
    print(f"{BOLD}{'='*66}{RESET}")
    print(f"  {GREEN}本地{RESET}: {OLLAMA_BASE}  模型: {OLLAMA_MODEL}")
    print(f"  {BLUE}Groq{RESET}:  {GROQ_BASE}  模型: {GROQ_MODEL}")
    print(f"  测试时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")

    all_o, all_g = [], []
    scenario_o, scenario_g = [], []

    # ── 基础 prompt 测试 ──────────────────────────────
    sep("测试 1-3：基础 Prompt 规模延迟")
    for label, prompt, max_tok, sys_p in PROMPTS:
        msg = [{"role":"user","content": prompt}]
        o_t, g_t = run_pair(label, msg, sys_p, max_tok, rounds=2)
        all_o.extend(o_t); all_g.extend(g_t)

    # ── UAV 核心场景（3轮）────────────────────────────
    sep("测试 3：UAV 指令生成核心场景（3 轮/场景）")
    for scene_name, scene_prompt in UAV_SCENARIOS:
        msg = [{"role":"user","content": scene_prompt}]
        o_t, g_t = run_pair(scene_name, msg, UAV_SYSTEM, 512, rounds=3)
        all_o.extend(o_t); all_g.extend(g_t)
        scenario_o.append((scene_name, o_t))
        scenario_g.append((scene_name, g_t))

    # ── 抖动测试 ──────────────────────────────────────
    o_j, g_j = run_jitter(rounds=5)
    all_o.extend(o_j); all_g.extend(g_j)

    # ── 汇总 ──────────────────────────────────────────
    print_final(all_o, all_g, scenario_o, scenario_g)

if __name__ == "__main__":
    main()
