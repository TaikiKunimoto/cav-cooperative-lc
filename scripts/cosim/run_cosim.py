#!/usr/bin/env python3
"""v2 と ns-3（VaN3Twin の v2-cosim）を閉ループで 1 run 回す。

v2 が SUMO を ``--num-clients 2`` で起動して待ち受け，ns-3 が 2 番目の TraCI クライアントとして繋ぐ（v2/cosim.py）。
空いている port を 2 つ選び，路側機は評価環境の調停区間（mainlane_edge）の中央に置く。v2 の結果（CSV）と，
v2・ns-3 のログ，起動した条件（``<name>__run.json``）を ``--out`` に書く。

使い方（リポジトリ直下から）::

    uv run python scripts/cosim/run_cosim.py --env weave --seed 1 --inflow 3000 --mlc 0.4 --out DIR
    uv run python scripts/cosim/run_cosim.py ... --ns3-arg txPower=10 --ns3-arg camHz=10   # ns-3 の条件を変える
    uv run python scripts/cosim/run_cosim.py ... --fake   # ns-3 の代わりに fake_ns3.py（全送信を 1 step 後に届ける）

ns-3 側の準備（VaN3Twin の組み立て，TraciClient の改修パッチ，v2-cosim の組み立て）は cosim/ns3/README.md。
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[2]
TRACI_DIR = REPO / "TraCI"
DEFAULT_NS3_DIR = Path.home() / "sim" / "VaN3Twin" / "ns-3-dev"
PEER_GRACE_S = 120.0  # v2 が終わってから相手（ns-3）が終わるのを待つ時間
STOP_SIGNALS = (signal.SIGTERM, signal.SIGINT, signal.SIGHUP)


class Interrupted(Exception):
    """この runner が外から（timeout・kill・Ctrl-C で）止められた。"""


def raise_interrupted(signum: int, _frame: object) -> None:
    raise Interrupted(signal.Signals(signum).name)


def free_ports(count: int) -> list[int]:
    socks = [socket.socket() for _ in range(count)]
    try:
        for s in socks:
            s.bind(("127.0.0.1", 0))
        return [s.getsockname()[1] for s in socks]
    finally:
        for s in socks:
            s.close()


def rsu_position(env_name: str) -> tuple[float, float]:
    """評価環境の調停区間の中央（中央の車線の，長さの半分の位置）。SUMO のネットワーク座標。

    区間が複数の edge の連なり（``zone_edges``）のときは，各 edge の中央の車線の形をつないだ折れ線の，長さの半分の位置。
    """
    sys.path.insert(0, str(TRACI_DIR))
    import sumolib

    from v2.environment import ENVIRONMENTS

    env = ENVIRONMENTS.get(env_name)
    if env is None:
        raise SystemExit(f"不明な --env '{env_name}'（利用可能: {', '.join(ENVIRONMENTS)}）")
    cfg = (TRACI_DIR / env.sumocfg).resolve()
    net_elem = ET.parse(cfg).getroot().find("input/net-file")
    if net_elem is None:
        raise SystemExit(f"{cfg} に net-file がありません")
    net = sumolib.net.readNet(str(cfg.parent / net_elem.get("value", "")))
    if not env.zone_edges:
        lanes = net.getEdge(env.mainlane_edge).getLanes()
        lane = lanes[len(lanes) // 2]
        x, y = sumolib.geomhelper.positionAtShapeOffset(lane.getShape(), lane.getLength() / 2)
        return float(x), float(y)
    shape: list[tuple[float, float]] = []
    for zone_edge in env.zone_edges:
        lanes = net.getEdge(zone_edge.edge).getLanes()
        shape.extend(lanes[len(lanes) // 2].getShape())  # つなぎ目は前の edge の終わりから次の始まりへの直線
    x, y = sumolib.geomhelper.positionAtShapeOffset(shape, sumolib.geomhelper.polyLength(shape) / 2)
    return float(x), float(y)


def ns3_binary(ns3_dir: Path) -> Path:
    found = [
        p
        for p in sorted((ns3_dir / "build" / "scratch").glob("ns3*-v2-cosim*"))
        if p.is_file() and os.access(p, os.X_OK)
    ]
    if not found:
        raise SystemExit(
            f"v2-cosim の実行ファイルが {ns3_dir}/build/scratch に見つかりません（cosim/ns3/README.md の手順で組み立てる）"
        )
    return found[0]


def stop(proc: subprocess.Popen[bytes]) -> None:
    """プロセスと，それが起動した子（SUMO など）をまとめて止める。"""
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=10)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def wait_both(v2: subprocess.Popen[bytes], peer: subprocess.Popen[bytes], timeout: float) -> str:
    """両方の終了を待つ。片方が異常終了したら，もう片方は待っても進まないので止める。"""
    deadline = time.monotonic() + timeout
    v2_done_at: float | None = None
    while True:
        v2_rc, peer_rc = v2.poll(), peer.poll()
        if v2_rc is not None and peer_rc is not None:
            return "ok" if v2_rc == 0 and peer_rc == 0 else f"v2_exit{v2_rc}_peer_exit{peer_rc}"
        if peer_rc not in (None, 0):
            stop(v2)
            return f"peer_exit{peer_rc}"
        if v2_rc not in (None, 0):
            stop(peer)
            return f"v2_exit{v2_rc}"
        if v2_rc == 0:
            v2_done_at = v2_done_at or time.monotonic()
            if time.monotonic() - v2_done_at > PEER_GRACE_S:
                stop(peer)
                return "peer_not_finished"
        if time.monotonic() > deadline:
            stop(v2)
            stop(peer)
            return "timeout"
        time.sleep(0.5)


def main() -> None:
    ap = argparse.ArgumentParser(description="v2 と ns-3 を閉ループで 1 run 回す")
    ap.add_argument("--env", required=True)
    ap.add_argument("--seed", required=True)
    ap.add_argument("--inflow", type=float, required=True, help="総流入量 Q [veh/h]")
    ap.add_argument("--mlc", type=float, required=True, help="必須LC車の比率 f")
    ap.add_argument("--out", type=Path, required=True, help="結果とログを書くディレクトリ")
    ap.add_argument("--name", default=None, help="出力名（既定: <env>_Q<inflow>_f<mlc>_s<seed>）")
    ap.add_argument("--set", dest="set_spec", default=None, help="v2 の定数の上書き（v2 の --set と同じ書式）")
    ap.add_argument("--policy", default=None, help="v2 の --policy")
    ap.add_argument("--obstacle", default=None, help="v2 の --obstacle（例 1,500,60。straight の封鎖に使う）")
    ap.add_argument("--ns3-dir", type=Path, default=DEFAULT_NS3_DIR, help="VaN3Twin の ns-3-dev")
    ap.add_argument(
        "--ns3-bin", type=Path, default=None, help="v2-cosim の実行ファイル（既定: --ns3-dir の build/scratch）"
    )
    ap.add_argument("--ns3-arg", action="append", default=[], help="ns-3 に渡す NAME=VALUE（例 txPower=10）。複数可")
    ap.add_argument("--fake", action="store_true", help="ns-3 の代わりに fake_ns3.py を使う")
    ap.add_argument("--no-records", action="store_true", help="ns-3 に通信品質の記録（recordsPrefix）を書かせない")
    ap.add_argument("--timeout", type=float, default=24 * 3600, help="1 run の上限 [s]")
    args = ap.parse_args()

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    name = args.name or f"{args.env}_Q{int(args.inflow)}_f{args.mlc}_s{args.seed}"
    sumo_port, bridge_port = free_ports(2)

    v2_cmd = [sys.executable, "-m", "v2", str(args.seed), str(args.inflow), str(args.mlc), "--env", args.env]
    v2_cmd += ["--nogui", "--cosim-port", str(bridge_port), "--sumo-port", str(sumo_port)]
    if args.set_spec:
        v2_cmd += ["--set", args.set_spec]
    if args.policy:
        v2_cmd += ["--policy", args.policy]
    if args.obstacle:
        v2_cmd += ["--obstacle", args.obstacle]
    v2_env = {**os.environ, "EVAL_OUTPUT_DIR": str(out), "EVAL_OUTPUT_NAME": name, "V2_COMM_LOG": "1"}
    v2_env["PYTHONUNBUFFERED"] = "1"  # 実行中でもログで進み具合が見えるように

    run_info: dict[str, object] = {"name": name, "sumo_port": sumo_port, "bridge_port": bridge_port}
    if args.fake:
        peer_cmd = [sys.executable, str(Path(__file__).with_name("fake_ns3.py"))]
        peer_cmd += ["--sumo-port", str(sumo_port), "--bridge-port", str(bridge_port)]
        peer_env = dict(os.environ)
        run_info["peer"] = "fake"
    else:
        rsu_x, rsu_y = rsu_position(args.env)
        binary = args.ns3_bin.resolve() if args.ns3_bin else ns3_binary(args.ns3_dir)
        peer_cmd = [str(binary), f"--sumoPort={sumo_port}", f"--bridgePort={bridge_port}"]
        peer_cmd += [f"--rsuX={rsu_x:.2f}", f"--rsuY={rsu_y:.2f}", f"--summaryFile={out / (name + '__ns3.txt')}"]
        if not args.no_records:  # 通信品質の記録（距離ごとの届き方・遅延・資源の使用率）
            peer_cmd += [f"--recordsPrefix={out / (name + '__ns3')}"]
        peer_cmd += [f"--{arg}" for arg in args.ns3_arg]
        lib_dir = args.ns3_dir / "build" / "lib"
        peer_env = {**os.environ, "LD_LIBRARY_PATH": f"{lib_dir}:{os.environ.get('LD_LIBRARY_PATH', '')}"}
        run_info.update({"peer": "ns3", "rsu": [rsu_x, rsu_y], "ns3_args": args.ns3_arg})
    run_info.update({"v2_cmd": v2_cmd, "peer_cmd": peer_cmd})

    # v2 と ns-3 は別のプロセスグループで動くので，この runner が止められたときは自分で止めてから終わる
    # （止めないと，外の timeout がこの runner だけを止め，v2・ns-3・SUMO が残って動き続ける）
    for sig in STOP_SIGNALS:
        signal.signal(sig, raise_interrupted)
    start = time.time()
    v2: subprocess.Popen[bytes] | None = None
    peer: subprocess.Popen[bytes] | None = None
    with open(out / f"{name}__v2.log", "w") as v2_log, open(out / f"{name}__peer.log", "w") as peer_log:
        try:
            v2 = subprocess.Popen(
                v2_cmd, cwd=TRACI_DIR, env=v2_env, stdout=v2_log, stderr=subprocess.STDOUT, start_new_session=True
            )
            peer = subprocess.Popen(
                peer_cmd, cwd=out, env=peer_env, stdout=peer_log, stderr=subprocess.STDOUT, start_new_session=True
            )
            status = wait_both(v2, peer, args.timeout)
        except Interrupted as e:
            status = f"interrupted_{e}"
        finally:
            for sig in STOP_SIGNALS:  # 止めている途中の 2 度目の signal で後始末が途切れないように
                signal.signal(sig, signal.SIG_IGN)
            for proc in (v2, peer):
                if proc is not None:
                    stop(proc)
    run_info.update({"status": status, "elapsed_s": round(time.time() - start, 1)})
    (out / f"{name}__run.json").write_text(json.dumps(run_info, ensure_ascii=False, indent=1))
    print(f"[cosim] {name}: {status} in {run_info['elapsed_s']} s（ログ: {out}/{name}__v2.log, __peer.log）")
    if status != "ok":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
