#!/usr/bin/env python3
"""对比算法A的9种策略组合,统计关键时间指标。"""
import subprocess, re, json, sys, os
from pathlib import Path
from itertools import product

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "src" / "main.py"

allocations = ["balanced"]
placements = ["single_row"]

def to_sec(t):
    if not t:
        return None
    h, m, s = map(int, t.split(":"))
    return h * 3600 + m * 60 + s

def fmt_sec(sec):
    if sec is None:
        return "N/A"
    h = sec // 3600
    m = (sec % 3600) // 60
    s = sec % 60
    return f"{h:02d}:{m:02d}:{s:02d}"

results = []
for alloc, place in product(allocations, placements):
    cmd = [
        sys.executable, str(SRC),
        "--allocation", alloc,
        "--placement", place,
    ]
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    proc = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, env=env, encoding="utf-8", errors="replace")
    out = proc.stdout
    if proc.returncode != 0:
        print(f"ERROR {alloc}/{place}: {proc.stderr[:500]}", file=sys.stderr)
        continue

    placed = re.search(r"成功摆放:\s*(\d+)\s*/", out)
    first_ready = re.search(r"首批就绪时刻:\s*(\d{2}:\d{2}:\d{2})", out)
    last_ready = re.search(r"末批就绪时刻:\s*(\d{2}:\d{2}:\d{2})", out)
    departed = re.search(r"成功起飞:\s*(\d+)\s*架", out)
    total_wait = re.search(r"总等待时间:\s*([\d.]+)\s*秒", out)
    avg_wait = re.search(r"平均等待:\s*([\d.]+)\s*秒/架", out)

    fr = to_sec(first_ready.group(1)) if first_ready else None
    lr = to_sec(last_ready.group(1)) if last_ready else None

    results.append({
        "allocation": alloc,
        "placement": place,
        "placed": int(placed.group(1)) if placed else None,
        "first_ready_sec": fr,
        "last_ready_sec": lr,
        "module_a_span_sec": lr - fr if fr and lr else None,
        "departed": int(departed.group(1)) if departed else None,
        "total_wait_sec": float(total_wait.group(1)) if total_wait else None,
        "avg_wait_sec": float(avg_wait.group(1)) if avg_wait else None,
    })

# 打印对比表
print("\n=== 算法A 策略对比 ===\n")
print(f"{'分配策略':<12} {'摆放策略':<14} {'摆放数':>6} {'首批就绪':>10} {'末批就绪':>10} {'A阶段跨度':>10} {'起飞数':>6} {'总等待':>8} {'平均等待':>8}")
print("-" * 90)
for r in results:
    print(f"{r['allocation']:<12} {r['placement']:<14} {r['placed']:>6} "
          f"{fmt_sec(r['first_ready_sec']):>10} {fmt_sec(r['last_ready_sec']):>10} "
          f"{r['module_a_span_sec'] if r['module_a_span_sec'] else 'N/A':>10} "
          f"{r['departed']:>6} {r['total_wait_sec']:>8.0f} {r['avg_wait_sec']:>8.1f}")

# 排序分析
print("\n=== 按不同目标排序 ===\n")
print("按 末批就绪时刻(模块A完成时间) 升序:")
for r in sorted(results, key=lambda x: (x['last_ready_sec'] is None, x['last_ready_sec']))[:5]:
    print(f"  {r['allocation']:<12} + {r['placement']:<14}: {fmt_sec(r['last_ready_sec'])} (摆放{r['placed']}架)")

print("\n按 模块A阶段跨度(末批-首批) 升序:")
for r in sorted(results, key=lambda x: (x['module_a_span_sec'] is None, x['module_a_span_sec']))[:5]:
    print(f"  {r['allocation']:<12} + {r['placement']:<14}: {r['module_a_span_sec']}s (摆放{r['placed']}架)")

print("\n按 成功起飞数 降序:")
for r in sorted(results, key=lambda x: (-(x['departed'] or 0), x['last_ready_sec'] or 0))[:5]:
    print(f"  {r['allocation']:<12} + {r['placement']:<14}: 起飞{r['departed']}架, 总等待{r['total_wait_sec']:.0f}s")

# 保存原始JSON
out_path = ROOT / "output" / "schedules" / "benchmark_a.json"
out_path.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
print(f"\n详细结果已保存: {out_path}")
