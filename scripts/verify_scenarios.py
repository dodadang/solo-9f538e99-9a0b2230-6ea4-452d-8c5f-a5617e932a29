#!/usr/bin/env python3
"""Key-scenario verification for the ADC sampling controller.

Runs, with the SAME runner/parser used by the FastAPI service:

  1. The canonical in-repo sample (sim/tb_sample.v) over a timing matrix of
     (adc_delay, reader_stall), asserting the protocol invariants, the
     <=2 fairness bound and the optimized latency targets for every
     combination.
  2. The skewed asymmetric corner (sim/tb_asym.v): ch0 x4 then ch1 x2.
  3. The optional skewed reader-stall corner (sim/tb_skew.v): ch0 x4 at the
     origin, reader not-ready for 36 cycles then continuously ready, ch1 x1
     at origin +22; all five readings must land within origin +75 cycles.
  4. The Yosys latch / cell-budget check (scripts/synth_check.sh).

Writes machine-readable results to reports/scenario_results.json and a
human-readable table to reports/verification_report.md.

Run:  python3 scripts/verify_scenarios.py
(Only the Python standard library is required.)
"""

from __future__ import annotations

import json
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

from app.sim_runner import _tool_env, find_tool, run_sample, run_skew  # noqa: E402
from app.traceparse import parse_trace  # noqa: E402

REPORTS = REPO_ROOT / "reports"
BUILD = REPO_ROOT / "build" / "verify"

# (label, adc_delay, reader_stall)
MATRIX = [
    ("default", 4, 2),
    ("fast_zero", 0, 0),
    ("delay1_stall0", 1, 0),
    ("small", 3, 1),
    ("medium", 10, 5),
    ("long", 50, 20),
    ("very_long", 100, 100),
    # The headline optimization point: delay=4, stall=10 must finish the
    # fourth delivery within 70 cycles of the first request (baseline: 100).
    ("headline_d4_s10", 4, 10),
]

# Optimized design performance budget for the canonical sample.
HEADLINE_FIRST_REQ_TO_FOURTH_BOUND = 70


def check(cond: bool, msg: str, failures: list[str]) -> bool:
    print(("  PASS " if cond else "  FAIL ") + msg)
    if not cond:
        failures.append(msg)
    return cond


def run_asym() -> dict:
    """Compile and run tb_asym.v, return parsed result."""
    BUILD.mkdir(parents=True, exist_ok=True)
    iverilog = find_tool("iverilog")
    vvp = find_tool("vvp")
    vvp_path = BUILD / "asym.vvp"
    cmd_c = [iverilog, "-g2012", "-Wall", "-o", str(vvp_path),
             str(REPO_ROOT / "rtl" / "adc_sample_ctrl.v"),
             str(REPO_ROOT / "sim" / "adc_model.v"),
             str(REPO_ROOT / "sim" / "tb_asym.v")]
    cp = subprocess.run(cmd_c, capture_output=True, text=True, env=_tool_env(), timeout=60)
    if cp.returncode != 0:
        raise RuntimeError(f"asym compile failed:\n{cp.stderr}")
    cmd_r = [vvp, str(vvp_path), "+adc_delay=4", "+reader_stall=2"]
    rp = subprocess.run(cmd_r, capture_output=True, text=True, env=_tool_env(), timeout=120)
    if "@@END result=OK" not in rp.stdout:
        raise RuntimeError(f"asym run did not end OK:\n{rp.stdout[-2000:]}\n{rp.stderr}")
    return parse_trace(rp.stdout, 4, 2)


def run_yosys_check() -> dict:
    script = REPO_ROOT / "scripts" / "synth_check.sh"
    cp = subprocess.run(["bash", str(script)], capture_output=True, text=True,
                         cwd=str(REPO_ROOT), timeout=300)
    log = (REPORTS / "yosys_synth.log").read_text(encoding="utf-8", errors="replace") if (REPORTS / "yosys_synth.log").exists() else ""
    return {
        "rc": cp.returncode,
        "pass": cp.returncode == 0 and "RESULT: PASS" in cp.stdout,
        "stdout_tail": "\n".join(cp.stdout.splitlines()[-6:]),
        "latch_free": ("no $latch / $_DLATCH_* cells" in cp.stdout),
        "check_problems_zero": "Found and reported 0 problems." in log,
    }


def main() -> int:
    REPORTS.mkdir(exist_ok=True)
    failures: list[str] = []
    started = datetime.now(timezone.utc).isoformat()
    matrix_results: list[dict] = []

    print("=" * 78)
    print("Scenario 1: canonical sample across timing matrix")
    print("=" * 78)
    default_full = None
    for label, d, s in MATRIX:
        print(f"\n[{label}] adc_delay={d} reader_stall={s}")
        t0 = time.monotonic()
        r = run_sample(d, s)
        dt = time.monotonic() - t0
        sm = r["summary"]
        if label == "default":
            default_full = r

        check(r["ok"], f"runner reports ok (elapsed {dt:.2f}s)", failures)
        # Discards are rule-derived in the TB (first strobe + each channel
        # switch); the parser must agree, and same-channel runs add no discard.
        check(sm["discarded_total"] >= 1 and sm["discarded_total"] <= 4,
              f"discard count within rule range (got {sm['discarded_total']})",
              failures)
        check(sm["deliveries"] == {"ch0": 2, "ch1": 2, "total": 4},
              f"deliveries 2/2 (got {sm['deliveries']})", failures)
        check(sm["requests_accepted"] == {"ch0": 2, "ch1": 2},
              f"accepted 2/2 (got {sm['requests_accepted']})", failures)
        check(sm["fairness"]["pass"] and sm["fairness"]["max_other_deliveries"] <= 2,
              f"fairness <=2 with max={sm['fairness']['max_other_deliveries']}", failures)
        check(all(c["pass"] for c in sm["checks"]),
              f"all {len(sm['checks'])} parsed/TB checks pass", failures)
        lat = {k: v["latency_issue_to_deliver_cycles"] for k, v in
               sm["first_request_latency"].items()}
        check(all(isinstance(v, int) and v > 0 for v in lat.values()),
              f"first-request issue->delivery cycles positive: {lat}", failures)
        check(sm["cycles_total"] > 0, f"trace cycles={sm['cycles_total']}", failures)

        # Headline budget: first request issue -> fourth read handshake < 70.
        first_issue = min(v["request_issue_cycle"] for v in
                          sm["first_request_latency"].values())
        last_delivery = max(d["cycle"] for d in r["handshakes"]["read"])
        span = last_delivery - first_issue
        if label == "headline_d4_s10":
            check(span < HEADLINE_FIRST_REQ_TO_FOURTH_BOUND,
                  f"d4/s10 first-request->4th-delivery {span} cycles "
                  f"(bound <{HEADLINE_FIRST_REQ_TO_FOURTH_BOUND})", failures)
        else:
            # For other parameter points the optimized pipeline must still
            # beat the original serial baseline's 100-cycle equivalent span
            # whenever the timing parameters make that bound meaningful.
            check(span <= 100 or d >= 50 or s >= 20,
                  f"{label} first-request->4th-delivery {span} cycles", failures)

        matrix_results.append({
            "label": label, "adc_delay": d, "reader_stall": s,
            "ok": r["ok"], "cycles_total": sm["cycles_total"],
            "discarded_total": sm["discarded_total"],
            "deliveries": sm["deliveries"],
            "first_latency_cycles": lat,
            "first_req_to_fourth_delivery_cycles": span,
            "fairness_max_other": sm["fairness"]["max_other_deliveries"],
            "fairness_pass": sm["fairness"]["pass"],
            "all_checks_pass": all(c["pass"] for c in sm["checks"]),
            "elapsed_sec": r["toolchain"]["elapsed_sec"],
        })

    # Monotonic scaling sanity: extreme timing must take more cycles than fast.
    fast = next(m for m in matrix_results if m["label"] == "fast_zero")
    very = next(m for m in matrix_results if m["label"] == "very_long")
    check(very["cycles_total"] > fast["cycles_total"],
          f"long timing ({very['cycles_total']} cyc) slower than fast "
          f"({fast['cycles_total']} cyc)", failures)

    print("\n" + "=" * 78)
    print("Scenario 2: asymmetric skewed traffic (ch0 x4, ch1 x2 after ch0 d1)")
    print("=" * 78)
    asym = run_asym()
    asm = asym["summary"]
    check(asym["ok"], "asym run ok", failures)
    check(asm["discarded_total"] >= 1,
          f"asym has rule-derived discards (got {asm['discarded_total']})", failures)
    check(asm["deliveries"] == {"ch0": 4, "ch1": 2, "total": 6},
          f"asym deliveries 4/2 (got {asm['deliveries']})", failures)
    check(asm["requests_accepted"] == {"ch0": 4, "ch1": 2},
          f"asym accepted 4/2 (got {asm['requests_accepted']})", failures)
    check(asm["fairness"]["pass"] and asm["fairness"]["max_other_deliveries"] <= 2,
          f"asym fairness max={asm['fairness']['max_other_deliveries']} pass", failures)
    check(all(c["pass"] for c in asm["checks"]),
          f"asym all checks pass: {[c['name'] for c in asm['checks'] if not c['pass']]}",
          failures)
    asym_summary = {k: asm[k] for k in ("cycles_total", "discarded_total",
                                        "deliveries", "requests_accepted", "checks")}
    asym_summary["fairness"] = asm["fairness"]

    print("\n" + "=" * 78)
    print("Scenario 3: optional skew-stall (reader stops 36 cyc, ch1 at origin+22)")
    print("=" * 78)
    skew = run_skew(adc_delay=4, skew_stall=36)
    skm = skew["summary"]
    check(skew["ok"], "skew run ok", failures)
    check(skm["requests_accepted"] == {"ch0": 4, "ch1": 1},
          f"skew accepted ch0=4/ch1=1 (got {skm['requests_accepted']})", failures)
    check(skm["deliveries"] == {"ch0": 4, "ch1": 1, "total": 5},
          f"skew deliveries 4/1 (got {skm['deliveries']})", failures)
    check(skm["discarded_total"] >= 1,
          f"skew has rule-derived discards (got {skm['discarded_total']})", failures)
    check(skm["fairness"]["pass"] and skm["fairness"]["max_other_deliveries"] <= 2,
          f"skew fairness max={skm['fairness']['max_other_deliveries']} pass", failures)
    check(all(c["pass"] for c in skm["checks"]),
          f"skew all checks pass: {[c['name'] for c in skm['checks'] if not c['pass']]}",
          failures)
    # Deadline: the TB emits skew_deadline_75; also recompute from the trace.
    deadline_check = next((c for c in skm["checks"] if c["name"] == "skew_deadline_75"),
                          None)
    check(deadline_check is not None and deadline_check["pass"],
          "skew TB deadline check skew_deadline_75 passed", failures)
    origin = min(v["request_issue_cycle"] for v in
                 skm["first_request_latency"].values())
    last_delivery = max(d["cycle"] for d in skew["handshakes"]["read"])
    skew_span = last_delivery - origin
    check(skew_span <= 75,
          f"skew origin->last-delivery {skew_span} cycles within 75", failures)
    # ch1 request exactly at origin + 22.
    ch1_issue = skm["first_request_latency"]["ch1"]["request_issue_cycle"]
    check(ch1_issue - origin == 22,
          f"skew ch1 request at origin+22 (got offset {ch1_issue - origin})", failures)
    skew_summary = {k: skm[k] for k in ("cycles_total", "discarded_total",
                                        "deliveries", "requests_accepted", "checks")}
    skew_summary["fairness"] = skm["fairness"]
    skew_summary["origin_cycle"] = origin
    skew_summary["origin_to_last_delivery_cycles"] = skew_span

    print("\n" + "=" * 78)
    print("Scenario 4: Yosys synthesis latch / cell-budget check")
    print("=" * 78)
    yosys_res = run_yosys_check()
    check(yosys_res["pass"], f"synth_check.sh rc=0 latch-free ({yosys_res['stdout_tail'][-1]})",
          failures)

    # ---- Persist artifacts --------------------------------------------------
    if default_full is not None:
        (REPORTS / "sample_default_response.json").write_text(
            json.dumps(default_full, ensure_ascii=False, indent=2), encoding="utf-8")
    (REPORTS / "asym_result.json").write_text(
        json.dumps({"summary": asym_summary,
                    "conversions": asym["conversions"],
                    "handshakes": asym["handshakes"]}, ensure_ascii=False, indent=2),
        encoding="utf-8")
    (REPORTS / "skew_result.json").write_text(
        json.dumps({"summary": skew_summary,
                    "conversions": skew["conversions"],
                    "handshakes": skew["handshakes"]}, ensure_ascii=False, indent=2),
        encoding="utf-8")
    payload = {
        "started_utc": started,
        "finished_utc": datetime.now(timezone.utc).isoformat(),
        "matrix": matrix_results,
        "asymmetric": asym_summary,
        "skew_stall": skew_summary,
        "yosys": yosys_res,
        "failures": failures,
        "overall_pass": not failures,
    }
    (REPORTS / "scenario_results.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    # ---- Markdown report ----------------------------------------------------
    lines = [
        "# 关键场景实测结果（scripts/verify_scenarios.py 生成）",
        "",
        f"运行时间（UTC）：{payload['finished_utc']}",
        "",
        "## 1. 随仓样例参数矩阵（两路各请求两笔）",
        "",
        "| 场景 | adc_delay | reader_stall | 总拍数 | 弃样 | 交付 ch0/ch1 | "
        "ch0 首笔提出→交付 | ch1 首笔提出→交付 | 首请求→第4笔交付 | 公平性最大他路 | 全部检查 |",
        "|---|---:|---:|---:|---:|---|---:|---:|---:|---:|:---:|",
    ]
    for m in matrix_results:
        lat = m["first_latency_cycles"]
        lines.append(
            f"| {m['label']} | {m['adc_delay']} | {m['reader_stall']} | "
            f"{m['cycles_total']} | {m['discarded_total']} | "
            f"{m['deliveries']['ch0']}/{m['deliveries']['ch1']} | "
            f"{lat['ch0']} | {lat['ch1']} | {m['first_req_to_fourth_delivery_cycles']} | "
            f"{m['fairness_max_other']} | "
            f"{'PASS' if m['all_checks_pass'] and m['fairness_pass'] else 'FAIL'} |"
        )
    lines += [
        "",
        "## 2. 非对称压测（ch0 连续 4 笔，ch1 在 ch0 首笔交付后请求 2 笔）",
        "",
        f"- 总拍数：{asym_summary['cycles_total']}",
        f"- 弃样总数：{asym_summary['discarded_total']}（首次选通 1 + 一次换路；"
        "粘性调度下同路连采不弃）",
        f"- 交付：ch0={asym_summary['deliveries']['ch0']}，"
        f"ch1={asym_summary['deliveries']['ch1']}",
        f"- 公平性：pass={asym_summary['fairness']['pass']}，"
        f"最大他路交付数={asym_summary['fairness']['max_other_deliveries']}（上限 2）",
        "",
        "## 3. 偏斜停收场景（电压路连提 4 笔，读端停收 36 拍后持续就绪，"
        "电流路起点后第 22 拍提 1 笔）",
        "",
        f"- 总拍数：{skew_summary['cycles_total']}",
        f"- 起点拍：{skew_summary['origin_cycle']}，"
        f"起点→最后一笔交付：{skew_summary['origin_to_last_delivery_cycles']} 拍（上限 75）",
        f"- 弃样总数：{skew_summary['discarded_total']}（首次选通 1 + 换路 1）",
        f"- 交付：ch0={skew_summary['deliveries']['ch0']}，"
        f"ch1={skew_summary['deliveries']['ch1']}",
        f"- 公平性：pass={skew_summary['fairness']['pass']}，"
        f"最大他路交付数={skew_summary['fairness']['max_other_deliveries']}（上限 2）",
        "",
        "## 4. Yosys 综合与锁存器/面积检查",
        "",
        f"- `scripts/synth_check.sh` 退出码：{yosys_res['rc']}",
        f"- 无 `$latch`/`$_DLATCH_*` 单元：{yosys_res['latch_free']}",
        f"- `check` 报告问题数为 0：{yosys_res['check_problems_zero']}",
        f"- 综合网表：`reports/adc_sample_ctrl_synth.v`，日志：`reports/yosys_synth.log`",
        "",
        "## 结论",
        "",
        f"**overall_pass = {payload['overall_pass']}**",
    ]
    if failures:
        lines += ["", "### 失败项", ""] + [f"- {f}" for f in failures]
    (REPORTS / "verification_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    print("\n" + "=" * 78)
    if failures:
        print(f"VERIFICATION FAILED: {len(failures)} issue(s)")
        for f in failures:
            print(" -", f)
        return 1
    print("ALL KEY SCENARIOS PASSED")
    print("Artifacts: reports/scenario_results.json, reports/verification_report.md,")
    print("           reports/sample_default_response.json, reports/asym_result.json,")
    print("           reports/skew_result.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
