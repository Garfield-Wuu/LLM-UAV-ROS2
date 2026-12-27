"""Replay the June parser comparison and check archived simulation counters offline."""
import csv
import json
from importlib import import_module
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parent
BENCH = ROOT / "0608_final_results"


def check(condition, message):
    if not condition:
        raise ValueError(message)


def verify_commands():
    bench = import_module("0608_final_results.run_experiment")
    tasks = json.loads((BENCH / "task_set.json").read_text(encoding="utf-8"))
    check(len({t["id"] for t in tasks}) == len(tasks) == 80, "Expected 80 distinct tasks")
    results = BENCH / "results"
    with (results / "summary_20260609_105507.csv").open(encoding="utf-8", newline="") as src:
        rows = list(csv.DictReader(src))
    table = {(r["model"], r["task_id"]): r for r in rows}
    check(len(table) == len(rows) == 320, "Missing or duplicate CSV records")

    print("Model               Direct  Robust  Sequence  Mean response time")
    for model in bench.MODELS:
        path = results / "raw" / (model.replace(":", "_") + ".json")
        raw = json.loads(path.read_text(encoding="utf-8"))
        records = {r["task_id"]: r for r in raw}
        check(len(records) == len(raw) == len(tasks), f"{model}: unexpected task count")
        for task in tasks:
            key = model, task["id"]
            row = records[task["id"]]
            check({k: str(v) for k, v in row.items()} == table.pop(key), f"{key}: CSV mismatch")
            check(row["run"] == 1 and json.loads(row["expected"]) == task["expected"]
                  and row["instruction"] == task["instruction"]
                  and row["category"] == task["category"], f"{key}: task mismatch")
            for group, parse in (("baseline", bench.extract_json_baseline),
                                 ("proposed", bench.extract_json_robust)):
                obj = parse(row["raw_response"])
                valid = bench.schema_valid(obj)
                match = valid and bench.primitive_match(obj, task["expected"])
                check((valid, match) == (row[group + "_r_json"], row[group + "_r_prim"]),
                      f"{key}: {group} score mismatch")
        counts = [sum(r[k] for r in raw) for k in
                  ("baseline_r_json", "proposed_r_json", "proposed_r_prim")]
        times = [r["latency_s"] for r in raw if r["latency_s"] > 0]
        print(f"{model:<20}{counts[0]:>3}/80  {counts[1]:>3}/80    {counts[2]:>3}/80  "
              f"{mean(times):.2f}s (n={len(times)})")
    check(not table, "Unmatched CSV rows")


def verify_scenarios():
    folder = ROOT / "scenario_eval" / "results"
    flags = ("completed_takeoff", "completed_arrived_all", "completed_target_seen",
             "completed_hover_observe", "completed_safe_return")
    for name, seeds in (("citypark_20260617_034122", [1000]),
                        ("lake_20260618_105819", [2000, 2001])):
        lines = (folder / f"{name}.jsonl").read_text(encoding="utf-8").splitlines()
        rows = [json.loads(line) for line in lines if line.strip()]
        check([r["seed"] for r in rows] == seeds, f"{name}: unexpected episodes")
        for r in rows:
            label = f'{r["scenario"]} seed={r["seed"]}'
            steps = r["primitives"]
            check(r["scenario"] == name.split("_")[0], label)
            check(len(steps) == r["num_primitives"], label)
            check(sum(p["success"] for p in steps) == r["num_success"], label)
            check(all(r[key] for key in flags) == r["task_completed"], label)
            check(r["total_tokens"] == r["total_prompt_tokens"] + r["total_completion_tokens"], label)
            print(f'{label}: {r["num_success"]}/{len(steps)} steps, '
                  f'completed={r["task_completed"]}, {r["fail_reason"]}')


if __name__ == "__main__":
    verify_commands()
    verify_scenarios()
