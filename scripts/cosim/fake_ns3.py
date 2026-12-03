#!/usr/bin/env python3
"""ns-3 の代わりに v2 の閉ループ連携を確かめる偽の相手。すべての送信を次の step に届ける。

ns-3（``cosim/ns3/v2-cosim.cc``）と同じ手順で v2 と SUMO に繋ぎ，同じ順番で受け渡す（手順は v2/cosim.py）。
届け先は，上りが路側機，下りと車車間が送信した step にネットワーク上にいた送信者以外の全車。遅延は 1 step で，
ロスは無い。v2 の統計モデルの遅延 0.1 s・ロス 0（``--set UL_DELAY=0.1,DL_DELAY=0.1,V2V_DELAY=0.1``）と同じ結果に
なるはずなので，v2 側の連携（SUMO の共有，step の対応，受信の扱い）の確かめに使う。run_cosim.py の ``--fake`` で使う。
"""

from __future__ import annotations

import argparse
import socket
import time

import traci

RSU_ID = "rsu"


def connect_bridge(port: int, timeout: float) -> socket.socket:
    deadline = time.monotonic() + timeout
    while True:
        try:
            sock = socket.create_connection(("127.0.0.1", port))
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return sock
        except OSError:
            if time.monotonic() > deadline:
                raise
            time.sleep(0.2)


def send_quietly(sock: socket.socket, data: str) -> None:
    try:
        sock.sendall(data.encode())
    except OSError:
        pass  # v2 が先に終わった。v2 が送った "Q" は読める


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sumo-port", type=int, required=True)
    ap.add_argument("--bridge-port", type=int, required=True)
    ap.add_argument("--timeout", type=float, default=60.0, help="接続を待つ秒数")
    ap.add_argument("--latency-us", type=int, default=50_000, help="受信に付ける遅延 [μs]（集計用の値）")
    args = ap.parse_args()

    bridge = connect_bridge(args.bridge_port, args.timeout)
    reader = bridge.makefile("rb")
    send_quietly(bridge, "R 1 0\n")  # step 1 の受信（まだ何も送られていない）。SUMO への問い合わせより前に送る
    conn = traci.connect(port=args.sumo_port, numRetries=int(args.timeout))
    conn.setOrder(2)
    conn.simulationStep()  # step 0 の終わり（v2 の最初の simulationStep と対）

    step = 0
    sent = received = 0
    while True:
        step += 1
        # step の問い合わせ。SUMO は v2 がこの step を終える（simulationStep を送る）まで答えない
        vehicles = conn.vehicle.getIDList()
        raw = reader.readline()
        if not raw or raw.strip() == b"Q":
            break
        tag, step_s, count_s = raw.decode().split()
        if tag != "T" or int(step_s) != step:
            raise RuntimeError(f"v2 から想定外の行: {raw!r}（step {step}）")
        lines: list[str] = []
        for _ in range(int(count_s)):
            msg_id, channel, sender, _size = reader.readline().decode().split()
            receivers = [RSU_ID] if channel == "uplink" else [v for v in vehicles if v != sender]
            lines += [f"{msg_id} {r} {args.latency_us}" for r in receivers]
            sent += 1
        received += len(lines)
        # 次の step の受信を，この step を終える前に送る（v2 は SUMO の step が進んだ直後にこれを読む）
        send_quietly(bridge, f"R {step + 1} {len(lines)}\n" + "".join(f"{line}\n" for line in lines))
        conn.simulationStep()
    conn.close()
    print(f"fake-ns3: steps={step} sent={sent} receptions_reported={received}")


if __name__ == "__main__":
    main()
