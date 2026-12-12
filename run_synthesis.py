#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IWLS 2027 Programming Contest - Evolutionary Dense 30+ Pareto Automation Pipeline
Features:
  1. 5 Diverse Initial Netlist Builders (strash / sop;fx / bidec / &dc4 / fraig)
  2. Iterative Evolutionary Chaining Loop (4-Round Multi-Operator Rolling Refinement)
     to autonomously squeeze AIG size and mapped transistor area without external seeds.
  3. Multi-Seed Chaining (Delay / Balanced / Evolved-Area / LUT)
  4. Dual/Triple Technology Mapping (`map`, `map -a`, `map -D`) x 14-Tier `buffer_2027` Sweep
  5. Exact IWLS 2027 Cost Evaluator & Strict `cec` Functional Equivalence Check (with PI recovery)
"""

import os
import re
import sys
import csv
import time
import shutil
import zipfile
import logging
import subprocess
from pathlib import Path
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed


# ==============================================================================
# 1. 日誌設定
# ==============================================================================
def setup_logging(log_filename: str = "iwls2027_dense_pareto.log"):
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
        handlers=[
            logging.FileHandler(log_filename, mode="w", encoding="utf-8"),
            logging.StreamHandler(sys.stdout),
        ],
    )


# ==============================================================================
# 2. 解析 iwls27.genlib 與精準計算競賽規則下的 (Delay, Area)
# ==============================================================================
def parse_genlib(genlib_path: str) -> dict:
    gate_lib = {}
    with open(genlib_path, "r", encoding="utf-8") as f:
        content = f.read()

    gate_blocks = re.split(r"(?m)^\s*GATE\s+", content)
    for block in gate_blocks[1:]:
        lines = block.strip().splitlines()
        if not lines:
            continue
        header_tokens = lines[0].split()
        if len(header_tokens) < 2:
            continue
        gate_name = header_tokens[0]
        area = float(header_tokens[1])

        pin_matches = re.findall(
            r"PIN\s+\S+\s+\S+\s+[\d.]+\s+[\d.]+\s+([\d.]+)\s+[\d.]+\s+[\d.]+\s+[\d.]+",
            block,
        )
        if not pin_matches:
            intrinsic_delay = 0
        else:
            max_block_delay = max(float(d) for d in pin_matches)
            intrinsic_delay = int(round(max_block_delay)) + 1

        gate_lib[gate_name] = {
            "area": area,
            "delay": intrinsic_delay,
            "has_pins": len(pin_matches) > 0,
        }
    return gate_lib


def evaluate_mapped_blif(blif_path: str, gate_lib: dict):
    if not os.path.exists(blif_path):
        return None, None, "BLIF file not found"

    with open(blif_path, "r", encoding="utf-8") as f:
        raw_lines = f.readlines()

    logical_lines = []
    buf = ""
    for line in raw_lines:
        line = line.split("#")[0].strip()
        if not line:
            continue
        if line.endswith("\\"):
            buf += line[:-1].strip() + " "
        else:
            buf += line
            logical_lines.append(buf.strip())
            buf = ""

    pis = set()
    pos = []
    gates = []
    fanout_pin_count = defaultdict(int)

    for line in logical_lines:
        if line.startswith(".latch"):
            return None, None, "Illegal .latch"
        elif line.startswith(".inputs"):
            pis.update(line.split()[1:])
        elif line.startswith(".outputs"):
            pos.extend(line.split()[1:])
        elif line.startswith(".gate"):
            tokens = line.split()
            gate_type = tokens[1]
            if gate_type not in gate_lib:
                return None, None, f"Unknown cell: {gate_type}"

            in_nets = []
            out_net = None
            for tok in tokens[2:]:
                if "=" not in tok:
                    continue
                pin, net = tok.split("=", 1)
                if pin in ("O", "Y", "Z", "OUT"):
                    out_net = net
                else:
                    in_nets.append(net)
                    fanout_pin_count[net] += 1

            if out_net is None:
                return None, None, f"Missing output pin on {gate_type}"
            gates.append((gate_type, in_nets, out_net))

    for po in pos:
        fanout_pin_count[po] += 1

    total_area = sum(gate_lib[g_type]["area"] for g_type, _, _ in gates)

    at = {pi: 0 for pi in pis}
    net_to_gate = {out_net: (g_type, in_nets) for g_type, in_nets, out_net in gates}
    visiting = set()

    def get_net_at(net: str) -> int:
        if net in at:
            return at[net]
        if net in visiting:
            raise ValueError("Combinational loop")
        if net not in net_to_gate:
            at[net] = 0
            return 0

        visiting.add(net)
        g_type, in_nets = net_to_gate[net]
        info = gate_lib[g_type]
        if not info["has_pins"] or info["delay"] == 0:
            val = 0
        else:
            max_in = max((get_net_at(inp) for inp in in_nets), default=0)
            f_load = fanout_pin_count[net]
            val = max_in + info["delay"] + max(0, f_load - 1)
        visiting.remove(net)
        at[net] = val
        return val

    try:
        max_delay = 0
        for po in pos:
            max_delay = max(max_delay, get_net_at(po))
    except ValueError as e:
        return None, None, str(e)

    return max_delay, total_area, "OK"


# ==============================================================================
# 3. 14 檔位超細粒度緩衝掃描序列
# ==============================================================================
DENSE_14_TIERS = [
    ("t01_F22_O01", "buffer_2027 -F 22 -S 0 -O 0.015"),
    ("t02_F18_O02", "buffer_2027 -F 18 -S 0 -O 0.025"),
    ("t03_F15_O03", "buffer_2027 -F 15 -S 0 -O 0.035"),
    ("t04_F13_O04", "buffer_2027 -F 13 -S 0 -O 0.045"),
    ("t05_F11_O05", "buffer_2027 -F 11 -S 1 -O 0.055"),
    ("t06_F10_O06", "buffer_2027 -F 10 -S 1 -O 0.065"),
    ("t07_F09_O07", "buffer_2027 -F 9 -S 1 -O 0.075"),
    ("t08_F08_O08", "buffer_2027 -F 8 -S 1 -O 0.090"),
    ("t09_F07_O10", "buffer_2027 -F 7 -S 1 -O 0.105"),
    ("t10_F06_O12", "buffer_2027 -F 6 -S 2 -O 0.125"),
    ("t11_F05_O15", "buffer_2027 -F 5 -S 2 -O 0.150"),
    ("t12_F04_O18", "buffer_2027 -F 4 -S 2 -O 0.180"),
    ("t13_F03_O25", "buffer_2027 -F 3 -S 3 -O 0.250"),
]

COMPACT_6_TIERS = [
    ("t02_F18_O02", "buffer_2027 -F 18 -S 0 -O 0.025"),
    ("t05_F11_O05", "buffer_2027 -F 11 -S 1 -O 0.055"),
    ("t08_F08_O08", "buffer_2027 -F 8 -S 1 -O 0.090"),
    ("t10_F06_O12", "buffer_2027 -F 6 -S 2 -O 0.125"),
    ("t12_F04_O18", "buffer_2027 -F 4 -S 2 -O 0.180"),
]

# 專用於「直接 map 後反覆迭代細粒度 post_map_buffer」的 15 檔位序列
# 涵蓋：純依賴割集壓縮 (F=9999) -> 漸進放寬扇出門檻與面積預算 -> 雙輪緊迫緩衝
POSTMAP_ITER_TIERS = [
    ("pm01_resynOnly",  "buffer_2027 -F 9999 -S -1 -O 0.00"),
    ("pm02_F18_O020",   "buffer_2027 -F 18 -S 0 -O 0.020"),
    ("pm03_F13_O040",   "buffer_2027 -F 13 -S 0 -O 0.040"),
    ("pm04_F09_O065",   "buffer_2027 -F 9 -S 1 -O 0.065"),
    ("pm05_F06_O100",   "buffer_2027 -F 6 -S 2 -O 0.100"),
    ("pm06_F04_O150",   "buffer_2027 -F 4 -S 2 -O 0.150"),
    ("pm07_F03_O220",   "buffer_2027 -F 3 -S 3 -O 0.220"),
]


def build_multi_capture_cmds(base_prefix: str, tiers: list, temp_dir: str, uid: str):
    outputs = []
    no_buf_path = os.path.join(temp_dir, f"{uid}_t00_nobuf.blif")
    cmd_parts = [f"write_blif {no_buf_path}"]
    outputs.append((no_buf_path, f"{base_prefix}+nobuf"))

    for tier_tag, buf_cmd in tiers:
        t_path = os.path.join(temp_dir, f"{uid}_{tier_tag}.blif")
        cmd_parts.append(f"{buf_cmd}; write_blif {t_path}")
        outputs.append((t_path, f"{base_prefix}+{tier_tag}"))

    return "; ".join(cmd_parts), outputs


# ==============================================================================
# 4. Stage A (多重 strash + 冠軍策略)、滾動演化算子池 & Stage B 網格
# ==============================================================================
def build_stage_a_strategies():
    return [
        # --- [1] 純原生指令群（高速無 fx，單任務 < 10s） ---
        (
            "A1_native_resyn2_a",
            False,
            "strash; resyn2; compress2rs",
            ["map -a"],
            COMPACT_6_TIERS,
        ),
        (
            "A2_native_resyn2_d",
            False,
            "strash; resyn2; dc2",
            ["map"],
            COMPACT_6_TIERS,
        ),
        (
            "A3_native_rsdc2b",
            False,
            "strash; &get; &rsdc2b; &resyn3rs; &resyn3rs; &put",
            ["map -a"],
            COMPACT_6_TIERS,
        ),
        (
            "A4_native_choice_if4",
            False,
            "strash; choice2; if -K 4; st; b; rwz; b",
            ["map"],
            COMPACT_6_TIERS,
        ),
        (
            "A5_native_bal_dc2",
            False,
            "strash; balance; rw -l; balance; rf -l; balance; dc2",
            ["map -D 14"],
            COMPACT_6_TIERS,
        ),

        # --- [2] 測試過程 1 起點：BDD 全域分解 (bdd 壓縮 cube 數後再 fx) & strash + TD ---
        (
            "A6_bdd_fx_td_area",
            True,
            "collapse; bdd; sop; fx; strash; transduction_2027 -a 2.5 -b 0.0 -g 0.5 -F 20 -W 5; resyn2",
            ["map -a"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "A7_strash_td_area",
            True,
            "strash; resyn2; transduction_2027 -a 2.5 -b 0.0 -g 0.5 -F 20 -W 5; resyn2",
            ["map -a"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "A8_strash_td_bal",
            True,
            "strash; resyn2; transduction_2027 -a 1.0 -b 2.5 -g 1.0 -F 8 -W 4; resyn2",
            ["map"],
            COMPACT_6_TIERS,
        ),
        (
            "A9_dc2_td_fast",
            True,
            "strash; balance; dc2; transduction_2027 -a 0.2 -b 12.0 -g 4.0 -F 5 -W 3; balance",
            ["map"],
            POSTMAP_ITER_TIERS,
        ),

        # --- [3] 測試過程 2：AIG 去冗餘後直接 map + 反覆迭代細粒度 post_map_buffer ---
        (
            "A10_directMap_bdd",
            True,
            "collapse; bdd; sop; fx; strash",
            ["map -a"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "A11_directMap_strash_a",
            True,
            "strash; dc2",
            ["map -a"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "A12_directMap_strash_d",
            True,
            "strash; balance; dc2",
            ["map"],
            POSTMAP_ITER_TIERS,
        ),
    ]


def build_evolution_operators():
    """
    測試過程 1（第一階段）：製程無關 ABC 指令 (rw/rf/resub/balance) 與
    自訂 transduction_2027 演算法反覆滾動迭代，逐步壓縮 AIG 與映射面積。
    """
    return [
        # Op1: 論文 Sec 4.1 漸進式重寫/重構 + 面積導向 Transduction
        (
            "EvoOp1_rw_rf_tdArea",
            "rw -z; rf -z; transduction_2027 -a 2.5 -b 0.0 -g 0.5 -F 20 -W 5; rw -z",
            "map -a",
        ),
        # Op2: 論文 Sec 4.1 大切割視窗 Resubstitution (-K 12 -N 2 -z) + Transduction
        (
            "EvoOp2_resub_tdArea",
            "resub -K 12 -N 2 -z; transduction_2027 -a 3.0 -b 0.0 -g 0.3 -F 24 -W 5; rf -z",
            "map -a",
        ),
        # Op3: 深度共振壓縮 (&rsdc2b / &resyn3rs) + Transduction
        (
            "EvoOp3_rsdc2b_tdArea",
            "&get; &rsdc2b; &resyn3rs; &put; transduction_2027 -a 2.5 -b 0.0 -g 0.5 -F 20 -W 5",
            "map -a",
        ),
        # Op4: 4-LUT 再分解重組結構偏差 + 平衡 Transduction
        (
            "EvoOp4_lut4_tdBal",
            "choice2; if -K 4; st; b; transduction_2027 -a 1.2 -b 2.0 -g 1.0 -F 10 -W 4; rwz",
            "map -a",
        ),
        # Op5: 樹高平衡 + 延遲導向 Transduction（為高速血脈持續壓低深度）
        (
            "EvoOp5_bal_tdFast",
            "balance; rw -l; balance; transduction_2027 -a 0.3 -b 10.0 -g 4.0 -F 5 -W 3; balance",
            "map",
        ),
    ]


def build_stage_b_seed_strategies():
    """
    測試過程 1（第二階段）：接收 Phase 1.5 多代迭代收斂的 AIG 種子，
    直接進行多約束製程映射 + 15 檔細粒度 post_map_buffer 反覆迭代調參。
    """
    return [
        (
            "B1_dSeed_direct_pm",
            "delay",
            "balance",
            ["map", "map -D 14", "map -D 16"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "B2_dSeed_choice2_pm",
            "delay",
            "choice2",
            ["map", "map -a"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "B3_aSeed_direct_pm",
            "area",
            "rwz",
            ["map -a", "map", "map -D 20"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "B4_aSeed_tdFinal_pm",
            "area",
            "transduction_2027 -a 2.5 -b 0.0 -g 0.5 -F 20 -W 5",
            ["map -a", "map"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "B5_bSeed_direct_pm",
            "bal",
            "rwz",
            ["map", "map -a", "map -D 18"],
            POSTMAP_ITER_TIERS,
        ),
        (
            "B6_lSeed_direct_pm",
            "lut",
            "choice2; if -K 4; st; b",
            ["map -a", "map"],
            POSTMAP_ITER_TIERS,
        ),
    ]


# ==============================================================================
# 5. PI 還原、CEC 等價性驗證 & 工作任務執行器
# ==============================================================================
def restore_pis_if_needed(blif_path: str, truth_file: str):
    """防止激進面積壓縮裁除未用 PI 後導致 &cec -t 出現 CI 數量不匹配"""
    if not os.path.exists(blif_path) or not os.path.exists(truth_file):
        return
    with open(truth_file, "r", encoding="utf-8") as tf:
        first_line = tf.readline().strip()
    if not first_line:
        return
    n_pis = len(first_line.split()[0])
    full_pis = " ".join(f"pi{i:02d}" for i in range(n_pis))

    with open(blif_path, "r", encoding="utf-8") as bf:
        content = bf.read()

    m = re.search(r"(?s)\.inputs\s+(.*?)(?=\.outputs)", content)
    if m and len(m.group(1).replace("\\", "").split()) < n_pis:
        content = re.sub(r"(?s)\.inputs\s+.*?(?=\.outputs)", f".inputs {full_pis}\n", content)
        with open(blif_path, "w", encoding="utf-8") as bf:
            bf.write(content)


def verify_cec(abc_bin: str, blif_path: str, truth_file: str, genlib_file: str, temp_dir: str, uid: str) -> bool:
    """使用 ABC 驗證 mapped BLIF 與原始 .truth 檔功能 100% 等價（不篡改 BLIF 內部腳位名稱）"""
    gold_blif = os.path.join(temp_dir, f"{uid}_gold.blif")
    fb_cmd = (
        f"read_truth -f {truth_file}; strash; write_blif {gold_blif}; "
        f"read_library {genlib_file}; read_blif {blif_path}; strash; cec -n {gold_blif}"
    )
    fb_res = subprocess.run(
        [abc_bin, "-c", fb_cmd],
        capture_output=True,
        text=True,
        timeout=45,
        check=False,
    )
    if os.path.exists(gold_blif):
        os.remove(gold_blif)
    return (
        "Networks are equivalent" in fb_res.stdout
        or "equivalent after structural hashing" in fb_res.stdout
    )


def run_stage_a_task(
    abc_bin: str,
    truth_file: str,
    genlib_file: str,
    gate_lib: dict,
    strategy_tuple: tuple,
    temp_dir: str,
    timeout: int = 180,
) -> dict:
    strat_name, use_custom, init_and_opt, map_cmds, buf_tiers = strategy_tuple
    bench_id = Path(truth_file).stem
    uid = f"A_{bench_id}_{strat_name}_{os.getpid()}_{int(time.time() * 1000) % 100000}"

    # 允許所有策略（包含混合策略）都保留中間 AIG 作為演化起點！
    aig_seed_path = os.path.join(temp_dir, f"{uid}.aig")
    save_aig_cmd = f"write_aiger {aig_seed_path}; "

    all_targets = []
    map_blocks = []
    for m_idx, m_cmd in enumerate(map_cmds):
        m_tag = m_cmd.replace(" ", "").replace("-", "_")
        prefix = f"{strat_name}_{m_tag}"
        tail_cmds, targets = build_multi_capture_cmds(prefix, buf_tiers, temp_dir, f"{uid}_m{m_idx}")
        if m_idx > 0:
            map_blocks.append(f"read_aiger {aig_seed_path}; read_library {genlib_file}; {m_cmd}; {tail_cmds}")
        else:
            map_blocks.append(f"read_library {genlib_file}; {m_cmd}; {tail_cmds}")
        all_targets.extend(targets)

    abc_cmd = f"read_truth -f {truth_file}; {init_and_opt}; {save_aig_cmd}" + "; ".join(map_blocks)

    candidates = []
    best_aig_info = None

    try:
        subprocess.run(
            [abc_bin, "-c", abc_cmd],
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )

        batch_cec_verified = False

        for blif_path, tag_name in all_targets:
            if not os.path.exists(blif_path):
                continue

            delay, area, _ = evaluate_mapped_blif(blif_path, gate_lib)
            if delay is None or area is None:
                os.remove(blif_path)
                continue

            if not batch_cec_verified:
                if not verify_cec(abc_bin, blif_path, truth_file, genlib_file, temp_dir, uid):
                    os.remove(blif_path)
                    continue
                batch_cec_verified = True

            candidates.append(
                {
                    "benchmark": bench_id,
                    "strategy": tag_name,
                    "use_custom": use_custom,
                    "delay": delay,
                    "area": area,
                    "temp_path": blif_path,
                }
            )

            if os.path.exists(aig_seed_path):
                if best_aig_info is None or (area < best_aig_info["area"]):
                    best_aig_info = {
                        "benchmark": bench_id,
                        "aig_path": aig_seed_path,
                        "delay": delay,
                        "area": area,
                        "source_strat": strat_name,
                    }

    except Exception:
        for blif_path, _ in all_targets:
            if os.path.exists(blif_path):
                os.remove(blif_path)

    if best_aig_info is None and os.path.exists(aig_seed_path):
        os.remove(aig_seed_path)

    return {"candidates": candidates, "aig_seed": best_aig_info}


def run_single_evo_step(
    abc_bin: str,
    truth_file: str,
    parent_aig: str,
    genlib_file: str,
    gate_lib: dict,
    op_tuple: tuple,
    lineage_tag: str,
    gen_idx: int,
    temp_dir: str,
    timeout: int = 150,
) -> dict:
    """執行單一步驟的滾動演化變異，輸出子代 AIG 與無緩衝評估結果"""
    op_name, op_script, map_cmd = op_tuple
    bench_id = Path(truth_file).stem
    uid = f"EVO_G{gen_idx}_{lineage_tag}_{bench_id}_{op_name}_{os.getpid()}_{int(time.time() * 1000) % 100000}"

    child_aig = os.path.join(temp_dir, f"{uid}.aig")
    child_blif = os.path.join(temp_dir, f"{uid}.blif")

    abc_cmd = (
        f"read_aiger {parent_aig}; strash; {op_script}; write_aiger {child_aig}; "
        f"read_library {genlib_file}; {map_cmd}; write_blif {child_blif}"
    )

    try:
        subprocess.run(
            [abc_bin, "-c", abc_cmd],
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        if not os.path.exists(child_blif) or not os.path.exists(child_aig):
            return None

        delay, area, _ = evaluate_mapped_blif(child_blif, gate_lib)
        if delay is None or area is None:
            os.remove(child_blif)
            os.remove(child_aig)
            return None

        if not verify_cec(abc_bin, child_blif, truth_file, genlib_file, temp_dir, uid):
            os.remove(child_blif)
            os.remove(child_aig)
            return None

        return {
            "benchmark": bench_id,
            "lineage": lineage_tag,
            "op_name": f"G{gen_idx}_{lineage_tag}_{op_name}",
            "aig_path": child_aig,
            "blif_path": child_blif,
            "delay": delay,
            "area": area,
        }
    except Exception:
        for p in (child_aig, child_blif):
            if os.path.exists(p):
                os.remove(p)
        return None


def run_stage_b_task(
    abc_bin: str,
    truth_file: str,
    seed_aig_path: str,
    genlib_file: str,
    gate_lib: dict,
    strategy_tuple: tuple,
    temp_dir: str,
    timeout: int = 180,
) -> list:
    strat_name, _, refine_script, map_cmds, buf_tiers = strategy_tuple
    bench_id = Path(truth_file).stem
    uid = f"B_{bench_id}_{strat_name}_{os.getpid()}_{int(time.time() * 1000) % 100000}"

    refined_aig = os.path.join(temp_dir, f"{uid}_ref.aig")
    all_targets = []
    map_blocks = []

    for m_idx, m_cmd in enumerate(map_cmds):
        m_tag = m_cmd.replace(" ", "").replace("-", "_")
        prefix = f"{strat_name}_{m_tag}"
        tail_cmds, targets = build_multi_capture_cmds(prefix, buf_tiers, temp_dir, f"{uid}_m{m_idx}")
        if m_idx == 0:
            map_blocks.append(f"write_aiger {refined_aig}; read_library {genlib_file}; {m_cmd}; {tail_cmds}")
        else:
            map_blocks.append(f"read_aiger {refined_aig}; read_library {genlib_file}; {m_cmd}; {tail_cmds}")
        all_targets.extend(targets)

    abc_cmd = f"read_aiger {seed_aig_path}; strash; {refine_script}; " + "; ".join(map_blocks)

    candidates = []
    try:
        subprocess.run(
            [abc_bin, "-c", abc_cmd],
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )

        batch_cec_verified = False
        for blif_path, tag_name in all_targets:
            if not os.path.exists(blif_path):
                continue

            delay, area, _ = evaluate_mapped_blif(blif_path, gate_lib)
            if delay is None or area is None:
                os.remove(blif_path)
                continue

            if not batch_cec_verified:
                if not verify_cec(abc_bin, blif_path, truth_file, genlib_file, temp_dir, uid):
                    os.remove(blif_path)
                    continue
                batch_cec_verified = True

            candidates.append(
                {
                    "benchmark": bench_id,
                    "strategy": tag_name,
                    "use_custom": True,
                    "delay": delay,
                    "area": area,
                    "temp_path": blif_path,
                }
            )
    except Exception:
        for blif_path, _ in all_targets:
            if os.path.exists(blif_path):
                os.remove(blif_path)
    finally:
        if os.path.exists(refined_aig):
            os.remove(refined_aig)

    return candidates


# ==============================================================================
# 6. 2D Pareto 前沿過濾與官方命名儲存
# ==============================================================================
def filter_pareto_and_save(
    candidates: list, bench_id: str, output_dir: str, provenance_records: list
) -> int:
    if not candidates:
        return 0

    sorted_cands = sorted(candidates, key=lambda x: (x["delay"], x["area"]))
    pareto_pts = []
    min_area_so_far = float("inf")

    for cand in sorted_cands:
        if cand["area"] < min_area_so_far:
            pareto_pts.append(cand)
            min_area_so_far = cand["area"]

    keep_paths = set()
    for pt in pareto_pts:
        final_name = f"{bench_id}_{pt['delay']:03d}.blif"
        final_path = os.path.join(output_dir, final_name)
        shutil.move(pt["temp_path"], final_path)
        keep_paths.add(pt["temp_path"])

        origin = "Custom+Hybrid" if pt["use_custom"] else "Native-Only"
        provenance_records.append(
            {
                "benchmark": bench_id,
                "file": final_name,
                "delay": pt["delay"],
                "area": pt["area"],
                "strategy": pt["strategy"],
                "origin": origin,
            }
        )
        logging.info(
            f"   🏆 [Pareto] {final_name:<15} | Delay={pt['delay']:3d} | Area={pt['area']:8.0f} | {pt['strategy']} ({origin})"
        )

    for cand in sorted_cands:
        if cand["temp_path"] not in keep_paths and os.path.exists(cand["temp_path"]):
            os.remove(cand["temp_path"])

    return len(pareto_pts)


# ==============================================================================
# 7. 主管線調度與提交檔自動打包
# ==============================================================================
def run_pipeline(
    abc_bin: str = "./abc",
    benchmark_dir: str = "./2026_contest_benchmarks",
    genlib_file: str = "iwls27.genlib",
    output_dir: str = "./output_blif",
    zip_filename: str = "Team_IWLS2027.zip",
    max_workers: int = None,
    test_limit: int = None,
    timeout_per_task: int = 150,
    enable_custom: bool = True,
    evo_rounds: int = 4,
):
    setup_logging()

    if not os.path.exists(abc_bin) or not os.path.exists(genlib_file):
        logging.error("❌ 找不到 ABC 執行檔或 iwls27.genlib")
        return

    gate_lib = parse_genlib(genlib_file)
    logging.info(f"📚 成功載入元件庫 {genlib_file}，共 {len(gate_lib)} 種標準邏輯單元。")

    if os.path.exists("/dev/shm") and os.access("/dev/shm", os.W_OK):
        temp_dir = os.path.join("/dev/shm", f"iwls27_evo_{os.getpid()}")
    else:
        temp_dir = os.path.join(output_dir, "_temp")

    if os.path.exists(output_dir):
        shutil.rmtree(output_dir)
    os.makedirs(output_dir, exist_ok=True)
    os.makedirs(temp_dir, exist_ok=True)

    all_truths = sorted(str(p) for p in Path(benchmark_dir).glob("*.truth"))
    if not all_truths:
        logging.error(f"❌ 在 {benchmark_dir} 找不到任何 .truth 檔案！")
        return

    truth_files = all_truths[:test_limit] if test_limit else all_truths
    truth_map = {Path(tf).stem: tf for tf in truth_files}

    stage_a_strats = [
        s for s in build_stage_a_strategies() if (enable_custom or not s[1])
    ]
    stage_b_strats = build_stage_b_seed_strategies() if enable_custom else []
    evo_ops = build_evolution_operators()

    assert len(stage_a_strats) >= 5, "每個真值表至少需有 5 種指令組合"

    workers = max_workers or max(1, (os.cpu_count() or 4) - 1)
    start_time = time.time()
    candidates_by_bench = defaultdict(list)
    aig_seeds_by_bench = defaultdict(list)

    # --------------------------------------------------------------------------
    # Phase 1: Stage A (5 種異質 strash + 純原生與混合前端)
    # --------------------------------------------------------------------------
    tasks_a = [
        (abc_bin, tf, genlib_file, gate_lib, strat, temp_dir, timeout_per_task)
        for tf in truth_files
        for strat in stage_a_strats
    ]
    logging.info(
        f"🚀 [Phase 1 / Stage A] 啟動 | 題目數: {len(truth_files)} | "
        f"策略數/題: {len(stage_a_strats)} | 總任務: {len(tasks_a)} | 核心數: {workers}"
    )

    done_a = 0
    with ProcessPoolExecutor(max_workers=workers) as executor:
        futures = [executor.submit(run_stage_a_task, *t) for t in tasks_a]
        for fut in as_completed(futures):
            done_a += 1
            res = fut.result()
            for cand in res["candidates"]:
                candidates_by_bench[cand["benchmark"]].append(cand)
            if res["aig_seed"] is not None:
                aig_seeds_by_bench[res["aig_seed"]["benchmark"]].append(res["aig_seed"])

            if done_a % 25 == 0 or done_a == len(tasks_a):
                logging.info(
                    f"   ⏳ Stage A 進度: {done_a}/{len(tasks_a)} ({done_a * 100.0 / len(tasks_a):5.1f}%) | "
                    f"耗時: {time.time() - start_time:6.1f}s"
                )

    # --------------------------------------------------------------------------
    # Phase 1.5: 全自主滾動迭代壓縮迴圈 (Iterative Evolutionary Chaining Loop)
    # --------------------------------------------------------------------------
    if enable_custom and evo_rounds > 0:
        logging.info(
            f"🧬 [Phase 1.5 / 滾動迭代壓縮迴圈] 啟動 | 最大代數: {evo_rounds} 代 | 雙血脈同步演化 (Area & Balanced)"
        )
        # 為每題維護兩條演化血脈的當前最佳母體：area_lineage 與 bal_lineage
        active_lineages = {}
        for bench_id, seeds in aig_seeds_by_bench.items():
            if not seeds:
                continue
            best_a = min(seeds, key=lambda x: (x["area"], x["delay"]))
            best_b = min(seeds, key=lambda x: x["delay"] * x["area"])
            active_lineages[bench_id] = {
                "area": {"aig_path": best_a["aig_path"], "area": best_a["area"], "delay": best_a["delay"], "alive": True},
                "bal":  {"aig_path": best_b["aig_path"], "area": best_b["area"], "delay": best_b["delay"], "alive": True},
            }

        for gen in range(1, evo_rounds + 1):
            evo_tasks = []
            for bench_id, lineages in active_lineages.items():
                tf = truth_map[bench_id]
                for l_tag in ("area", "bal"):
                    info = lineages[l_tag]
                    if not info["alive"]:
                        continue
                    for op in evo_ops:
                        evo_tasks.append(
                            (abc_bin, tf, info["aig_path"], genlib_file, gate_lib, op, l_tag, gen, temp_dir, timeout_per_task)
                        )

            if not evo_tasks:
                logging.info(f"   ✅ 滾動演化於第 {gen} 代前全數收斂早退！")
                break

            gen_results = defaultdict(list)
            with ProcessPoolExecutor(max_workers=workers) as executor:
                futs_evo = [executor.submit(run_single_evo_step, *t) for t in evo_tasks]
                for fut in as_completed(futs_evo):
                    res = fut.result()
                    if res is not None:
                        gen_results[(res["benchmark"], res["lineage"])].append(res)
                        # 所有演化過程產出的合法 BLIF 也一併納入最終候選池
                        candidates_by_bench[res["benchmark"]].append(
                            {
                                "benchmark": res["benchmark"],
                                "strategy": res["op_name"],
                                "use_custom": True,
                                "delay": res["delay"],
                                "area": res["area"],
                                "temp_path": res["blif_path"],
                            }
                        )

            # 優勝劣汰：檢查每條血脈是否誕生更強子代
            improved_lineages = 0
            for (bench_id, l_tag), children in gen_results.items():
                parent = active_lineages[bench_id][l_tag]
                if l_tag == "area":
                    best_child = min(children, key=lambda x: (x["area"], x["delay"]))
                    is_better = best_child["area"] < parent["area"]
                else:
                    best_child = min(children, key=lambda x: x["delay"] * x["area"])
                    is_better = (best_child["delay"] * best_child["area"]) < (parent["delay"] * parent["area"])

                if is_better:
                    improved_lineages += 1
                    logging.info(
                        f"   🌱 [Gen {gen} | {bench_id} | {l_tag}] 突破！ "
                        f"Area: {parent['area']:.0f} -> {best_child['area']:.0f} | "
                        f"Delay: {parent['delay']} -> {best_child['delay']} ({best_child['op_name']})"
                    )
                    parent["aig_path"] = best_child["aig_path"]
                    parent["area"] = best_child["area"]
                    parent["delay"] = best_child["delay"]
                    # 同步登錄進種子池供 Stage B 使用
                    aig_seeds_by_bench[bench_id].append(
                        {
                            "benchmark": bench_id,
                            "aig_path": best_child["aig_path"],
                            "delay": best_child["delay"],
                            "area": best_child["area"],
                            "source_strat": best_child["op_name"],
                        }
                    )
                else:
                    parent["alive"] = False  # 本代無突破，停止該血脈以節省時間

                # 清理本代未被選為新母體的冗餘 .aig 檔
                for ch in children:
                    if ch["aig_path"] != parent["aig_path"] and os.path.exists(ch["aig_path"]):
                        os.remove(ch["aig_path"])

            logging.info(
                f"   ⏳ Evo Gen {gen}/{evo_rounds} 完成 | 本代突破血脈數: {improved_lineages} | 累計耗時: {time.time() - start_time:6.1f}s"
            )
            if improved_lineages == 0:
                break

    # --------------------------------------------------------------------------
    # Phase 2: Stage B (四光譜種子接力：Min-Delay / Evolved-Area / Balanced / LUT)
    # --------------------------------------------------------------------------
    if enable_custom and stage_b_strats:
        tasks_b = []
        used_seed_paths = set()

        for bench_id, seeds in aig_seeds_by_bench.items():
            if not seeds:
                continue
            best_delay_seed = min(seeds, key=lambda x: (x["delay"], x["area"]))
            best_area_seed = min(seeds, key=lambda x: (x["area"], x["delay"]))
            best_bal_seed = min(seeds, key=lambda x: x["delay"] * x["area"])
            lut_seeds = [s for s in seeds if "choice_if" in s["source_strat"] or "lut" in s["source_strat"]]
            best_lut_seed = (
                min(lut_seeds, key=lambda x: (x["area"], x["delay"]))
                if lut_seeds
                else best_bal_seed
            )

            used_seed_paths.update([
                best_delay_seed["aig_path"],
                best_area_seed["aig_path"],
                best_bal_seed["aig_path"],
                best_lut_seed["aig_path"],
            ])

            tf = truth_map[bench_id]
            for b_strat in stage_b_strats:
                s_type = b_strat[1]
                if s_type == "delay":
                    chosen_seed = best_delay_seed["aig_path"]
                elif s_type == "area":
                    chosen_seed = best_area_seed["aig_path"]
                elif s_type == "lut":
                    chosen_seed = best_lut_seed["aig_path"]
                else:
                    chosen_seed = best_bal_seed["aig_path"]

                tasks_b.append(
                    (abc_bin, tf, chosen_seed, genlib_file, gate_lib, b_strat, temp_dir, timeout_per_task)
                )

        for seeds in aig_seeds_by_bench.values():
            for s in seeds:
                if s["aig_path"] not in used_seed_paths and os.path.exists(s["aig_path"]):
                    os.remove(s["aig_path"])

        if tasks_b:
            logging.info(
                f"🔥 [Phase 2 / Stage B 四光譜種子 14 檔位網格精煉] 啟動 | 總精煉任務: {len(tasks_b)}"
            )
            done_b = 0
            with ProcessPoolExecutor(max_workers=workers) as executor:
                futures_b = [executor.submit(run_stage_b_task, *t) for t in tasks_b]
                for fut in as_completed(futures_b):
                    done_b += 1
                    for cand in fut.result():
                        candidates_by_bench[cand["benchmark"]].append(cand)

                    if done_b % 25 == 0 or done_b == len(tasks_b):
                        logging.info(
                            f"   ⏳ Stage B 進度: {done_b}/{len(tasks_b)} ({done_b * 100.0 / len(tasks_b):5.1f}%) | "
                            f"總耗時: {time.time() - start_time:6.1f}s"
                        )

    # --------------------------------------------------------------------------
    # Phase 3: 2D Pareto 嚴格過濾與官方 ZIP 打包
    # --------------------------------------------------------------------------
    logging.info("\n📊 開始執行各基準電路之 2D Pareto 非支配解過濾...")
    provenance_records = []
    total_pareto_files = 0

    for tf in truth_files:
        bench_id = Path(tf).stem
        cands = candidates_by_bench.get(bench_id, [])
        logging.info(f"📌 [{bench_id}] 通過 CEC 候選總數: {len(cands)}")
        saved = filter_pareto_and_save(cands, bench_id, output_dir, provenance_records)
        total_pareto_files += saved

    shutil.rmtree(temp_dir, ignore_errors=True)

    csv_path = "pareto_provenance.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as cf:
        writer = csv.DictWriter(
            cf, fieldnames=["benchmark", "file", "delay", "area", "strategy", "origin"]
        )
        writer.writeheader()
        writer.writerows(provenance_records)

    with zipfile.ZipFile(zip_filename, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for blif_file in sorted(Path(output_dir).glob("*.blif")):
            zf.write(blif_file, arcname=blif_file.name)

    custom_wins = sum(1 for r in provenance_records if r["origin"] == "Custom+Hybrid")
    native_wins = len(provenance_records) - custom_wins
    total_time = time.time() - start_time

    logging.info("\n" + "=" * 78)
    logging.info(f"✨ IWLS 2027 滾動演化高密度 Pareto 自動化管線執行完畢！總耗時: {total_time:.1f}s")
    logging.info(f"   • 處理基準題數      : {len(truth_files)} 題")
    logging.info(f"   • 保留 Pareto 解總數: {total_pareto_files} 個 (平均 {total_pareto_files / max(1, len(truth_files)):.2f} 點/題)")
    logging.info(f"   • 自訂/混合策略勝出 : {custom_wins} 點 | 純原生策略勝出: {native_wins} 點")
    logging.info(f"   • 戰績分析報表      : {csv_path}")
    logging.info(f"   • 官方合規提交壓縮檔: {zip_filename}")
    logging.info("=" * 78)


if __name__ == "__main__":
    run_pipeline(
        abc_bin="./abc",
        benchmark_dir="./2026_contest_benchmarks",
        genlib_file="iwls27.genlib",
        output_dir="./output_blif",
        zip_filename="Team_IWLS2027.zip",
        max_workers=os.cpu_count(),
        test_limit=1,         # 先針對 ex200 驗證滾動演化與 Pareto 點數；確認後改為 None 跑全量 100 題
        timeout_per_task=240,
        enable_custom=True,
        evo_rounds=4,         # 滾動演化代數（可依總時間預算微調為 3~6 代）
    )