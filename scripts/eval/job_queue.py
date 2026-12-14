#!/usr/bin/env python3
"""実行リスト（1 行が 1 run のシェルのコマンド）をいくつも受け取り，1 つの待ち行列で回す（TSK-181）。

1 台のマシンで，種類の違う run（ns-3・統計モデル・理想通信など）をコアを取り合わずに回すためのもの。標準ライブラリだけで動く。

並べ方と始め方::

    - ``--list 名前=パス`` を渡した順に並べる。同じリストの中は行の順。空の行と ``#`` で始まる行は飛ばす。
    - 回している本数が ``--slots`` より少なければ，先頭から見て「種類の上限（``--cap 名前=本数``）に達していない」
      最初の run を始める。長い run のリストを先に渡し，種類の上限を付けると，空いたコアに次のリストの run が入る。
    - 空きメモリ（Linux の MemAvailable）が ``--min-free-gb`` を下回る間は，新しい run を始めない。
    - run は ``bash -c <行>`` で，新しいセッション（プロセスグループ）として始める。待ち行列が止まっても run は止まらない。

状態（``--state`` のフォルダ）::

    events.tsv      始めた・終わったの記録（時刻，start/end，run の ID，pid，rc，秒，コマンドのハッシュ）。追記だけ
    queue.log       人が読む記録
    logs/<名前>/<行番号>.log   run の標準出力・標準エラー
    queue.pid       回している待ち行列の pid（同じフォルダで 2 つ回さないため）

止め方・変え方（回している間に，状態のフォルダにファイルを置く）::

    slots   中身の数を同時に回す本数にする（例 ``echo 18 > slots``）
    caps    ``名前=本数`` の行で種類の上限を変える
    pause   あるあいだ新しい run を始めない（回している run はそのまま）
    stop    新しい run を始めず，回している run が終わったら待ち行列を終える

続きから回す: 同じ ``--state`` で回し直すと，rc 0 で終わった run は飛ばす。前の待ち行列が始めてまだ動いている run は，
終わるまで本数に数えて待つ（rc は分からないので「unknown」として記録する）。rc 0 以外で終わった run と unknown は，
``--requeue failed,unknown`` を付けたときだけ回し直す（run のスクリプトは済んだ run を飛ばすので，回し直しは安い）。

使い方::

    python3 scripts/eval/job_queue.py run --state ~/runs/q --slots 20 \\
        --list cam=lists/ns3_cam.txt --list ideal=lists/ideal_all.txt --list ns3=lists/ns3_all.txt \\
        --list stat=lists/stat_all.txt --cap cam=10 --min-free-gb 6
    python3 scripts/eval/job_queue.py status --state ~/runs/q
    python3 scripts/eval/job_queue.py kill --state ~/runs/q      # 回している run を全部止める（SIGTERM）
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from datetime import datetime
import hashlib
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

EVENTS = "events.tsv"
QUEUE_LOG = "queue.log"
PID_FILE = "queue.pid"


@dataclass
class QueueJob:
    """待ち行列の 1 run（リストの 1 行）。"""

    label: str  # リストの名前
    line_no: int  # リストの中の行番号（1 から。ファイルの物理的な行）
    command: str
    order: int  # 待ち行列の中の順番（小さいほど先）

    @property
    def id(self) -> str:
        return f"{self.label}:{self.line_no}"

    @property
    def digest(self) -> str:
        """コマンドのハッシュ（リストを書き換えたまま続きから回したときに気づくため）。"""
        return hashlib.sha1(self.command.encode()).hexdigest()[:10]

    @classmethod
    def read_list(cls, label: str, path: Path, start_order: int) -> list[QueueJob]:
        if not path.is_file():
            raise ValueError(f"実行リストがありません（期待: ファイル，受け取り: {path}）")
        jobs = []
        for i, raw in enumerate(path.read_text().splitlines(), 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            jobs.append(cls(label=label, line_no=i, command=line, order=start_order + len(jobs)))
        return jobs


@dataclass
class EventLog:
    """events.tsv の読み書き。"""

    path: Path
    started: dict[str, tuple[int, str, float]] = field(default_factory=dict)  # id → (pid, digest, 始めた時刻)
    ended: dict[str, str] = field(default_factory=dict)  # id → rc（"0"・"1"・…・"unknown"）
    durations: dict[str, float] = field(default_factory=dict)  # id → 秒

    COLUMNS = ("time", "event", "id", "pid", "rc", "seconds", "digest")

    @classmethod
    def load(cls, path: Path) -> EventLog:
        log = cls(path)
        if not path.exists():
            path.write_text("\t".join(cls.COLUMNS) + "\n")
            return log
        for raw in path.read_text().splitlines()[1:]:
            cols = raw.split("\t")
            if len(cols) != len(cls.COLUMNS):
                continue  # 書きかけで止まった行
            when, event, job_id, pid, rc, seconds, digest = cols
            if event == "start":
                log.started[job_id] = (int(pid), digest, datetime.fromisoformat(when).timestamp())
                log.ended.pop(job_id, None)
            elif event == "end":
                log.ended[job_id] = rc
                if seconds:
                    log.durations[job_id] = float(seconds)
        return log

    def append(
        self, event: str, job_id: str, pid: int, rc: str = "", seconds: float | None = None, digest: str = ""
    ) -> None:
        when = datetime.now().isoformat(timespec="seconds")
        sec = "" if seconds is None else f"{seconds:.1f}"
        with open(self.path, "a") as fh:
            fh.write("\t".join([when, event, job_id, str(pid), rc, sec, digest]) + "\n")
            fh.flush()
            os.fsync(fh.fileno())
        if event == "start":
            self.started[job_id] = (pid, digest, time.time())
            self.ended.pop(job_id, None)
        else:
            self.ended[job_id] = rc
            if seconds is not None:
                self.durations[job_id] = seconds


class Proc:
    """プロセスの状態を見る（Linux は /proc，それ以外は ps）。"""

    @staticmethod
    def alive(pid: int) -> bool:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        return True

    @staticmethod
    def cmdline(pid: int) -> str:
        proc = Path(f"/proc/{pid}/cmdline")
        if proc.exists():
            try:
                return proc.read_bytes().replace(b"\0", b" ").decode(errors="ignore").strip()
            except OSError:
                return ""
        r = subprocess.run(["ps", "-o", "command=", "-p", str(pid)], capture_output=True, text=True, check=False)
        return r.stdout.strip()

    @staticmethod
    def mem_available_gb() -> float | None:
        """Linux の MemAvailable [GB]。取れないマシンでは None（メモリでは止めない）。"""
        try:
            for line in Path("/proc/meminfo").read_text().splitlines():
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) / 1024 / 1024
        except OSError:
            return None
        return None


@dataclass
class Running:
    job: QueueJob
    pid: int
    started_at: float
    popen: subprocess.Popen[bytes] | None  # 前の待ち行列が始めた run は None（rc が取れない）


class JobQueue:
    """待ち行列の本体。"""

    def __init__(
        self,
        state: Path,
        jobs: list[QueueJob],
        slots: int,
        caps: dict[str, int],
        min_free_gb: float,
        stagger_s: float,
        poll_s: float,
        requeue: set[str],
    ) -> None:
        self.state = state
        self.jobs = jobs
        self.slots = slots
        self.caps = dict(caps)
        self.min_free_gb = min_free_gb
        self.stagger_s = stagger_s
        self.poll_s = poll_s
        self.events = EventLog.load(state / EVENTS)
        self.running: dict[str, Running] = {}
        self.pending: list[QueueJob] = []
        self._last_start = 0.0
        self._last_note = ""
        self._prepare(requeue)

    # --- 記録 -------------------------------------------------------------
    def note(self, msg: str) -> None:
        line = f"[{datetime.now().strftime('%m-%d %H:%M:%S')}] {msg}"
        print(line, flush=True)
        with open(self.state / QUEUE_LOG, "a") as fh:
            fh.write(line + "\n")

    def _note_once(self, msg: str) -> None:
        """同じ知らせを続けて書かない（メモリ待ちなど）。"""
        if msg != self._last_note:
            self.note(msg)
            self._last_note = msg

    # --- 続きから回す準備 ---------------------------------------------------
    def _prepare(self, requeue: set[str]) -> None:
        by_id = {j.id: j for j in self.jobs}
        changed = [j.id for j in self.jobs if j.id in self.events.started and self.events.started[j.id][1] != j.digest]
        if changed:
            self.note(f"注意: 前に始めたときとコマンドが変わった行が {len(changed)} 件あります（例 {changed[:3]}）")
        adopted = 0
        for job_id, (pid, _digest, t0) in self.events.started.items():
            if job_id in self.events.ended or job_id not in by_id:
                continue
            job = by_id[job_id]
            if Proc.alive(pid) and job.command[:40] in Proc.cmdline(pid):
                self.running[job_id] = Running(job, pid, t0, None)
                adopted += 1
            else:
                self.events.append("end", job_id, pid, rc="unknown")
        for job in self.jobs:
            if job.id in self.running:
                continue
            rc = self.events.ended.get(job.id)
            if (
                rc is None
                or (rc == "unknown" and "unknown" in requeue)
                or (rc not in ("0", "unknown") and "failed" in requeue)
            ):
                self.pending.append(job)
        self.pending.sort(key=lambda j: j.order)
        done = sum(1 for j in self.jobs if self.events.ended.get(j.id) == "0")
        self.note(
            f"待ち行列: 全 {len(self.jobs)} 本，済み {done}，回している途中から引き継ぎ {adopted}，これから {len(self.pending)}"
        )

    # --- 回す ---------------------------------------------------------------
    def _read_controls(self) -> tuple[bool, bool]:
        slots_file = self.state / "slots"
        if slots_file.exists():
            try:
                n = int(slots_file.read_text().strip())
                if n >= 0 and n != self.slots:
                    self.note(f"同時に回す本数を {self.slots} → {n} にしました")
                    self.slots = n
            except ValueError:
                self._note_once(f"slots の中身が数ではありません（受け取り: {slots_file.read_text()[:20]!r}）")
        caps_file = self.state / "caps"
        if caps_file.exists():
            caps = parse_caps([ln for ln in caps_file.read_text().splitlines() if ln.strip()])
            if caps != {k: v for k, v in self.caps.items() if k in caps}:
                self.note(f"種類の上限を {caps} にしました")
                self.caps.update(caps)
        return (self.state / "pause").exists(), (self.state / "stop").exists()

    def _next_job(self) -> QueueJob | None:
        per_label = Counter(r.job.label for r in self.running.values())
        for i, job in enumerate(self.pending):
            cap = self.caps.get(job.label)
            if cap is None or per_label[job.label] < cap:
                return self.pending.pop(i)
        return None

    def _start(self, job: QueueJob) -> None:
        log_dir = self.state / "logs" / job.label
        log_dir.mkdir(parents=True, exist_ok=True)
        with open(log_dir / f"{job.line_no}.log", "ab") as out:
            popen = subprocess.Popen(
                ["bash", "-c", job.command],
                stdout=out,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
            )
        self.running[job.id] = Running(job, popen.pid, time.time(), popen)
        self.events.append("start", job.id, popen.pid, digest=job.digest)
        self._last_start = time.time()

    def _reap(self) -> None:
        for job_id, run in list(self.running.items()):
            if run.popen is not None:
                rc = run.popen.poll()
                if rc is None:
                    continue
                rc_text = str(rc)
            else:
                if Proc.alive(run.pid):
                    continue
                rc_text = "unknown"
            seconds = time.time() - run.started_at
            self.events.append("end", job_id, run.pid, rc=rc_text, seconds=seconds)
            del self.running[job_id]
            if rc_text not in ("0", "unknown"):
                self.note(
                    f"rc {rc_text}: {job_id}（{seconds / 60:.1f} 分）ログ logs/{run.job.label}/{run.job.line_no}.log"
                )

    def run(self) -> None:
        stopping = False

        def _on_term(signum: int, _frame: object) -> None:
            nonlocal stopping
            stopping = True
            self.note(f"シグナル {signum} を受けました。新しい run は始めません（回している run はそのまま）")

        signal.signal(signal.SIGTERM, _on_term)
        signal.signal(signal.SIGINT, _on_term)
        last_report = time.time()
        while True:
            self._reap()
            paused, stop = self._read_controls()
            if stopping:
                break
            if stop and not self.running:
                self.note("stop があるので終えます")
                break
            if not self.pending and not self.running:
                self.note("すべての run が終わりました")
                break
            if not paused and not stop:
                self._fill()
            if time.time() - last_report > 1800:
                self.note(self.summary_line())
                last_report = time.time()
            time.sleep(self.poll_s)

    def _fill(self) -> None:
        while len(self.running) < self.slots and self.pending:
            if time.time() - self._last_start < self.stagger_s:
                return
            free = Proc.mem_available_gb()
            if free is not None and free < self.min_free_gb:
                self._note_once(f"空きメモリ {free:.1f} GB < {self.min_free_gb} GB なので新しい run を待たせます")
                return
            job = self._next_job()
            if job is None:
                return
            self._start(job)

    def summary_line(self) -> str:
        ended = Counter(self.events.ended.get(j.id) for j in self.jobs)
        failed = sum(n for rc, n in ended.items() if rc not in (None, "0", "unknown"))
        return (
            f"済み {ended.get('0', 0)}，失敗 {failed}，不明 {ended.get('unknown', 0)}，"
            f"回している {len(self.running)}，これから {len(self.pending)}（同時 {self.slots}）"
        )


def parse_caps(items: list[str]) -> dict[str, int]:
    caps: dict[str, int] = {}
    for item in items:
        name, sep, value = item.partition("=")
        if not sep or not name.strip() or not value.strip().isdigit():
            raise ValueError(f"種類の上限は 名前=本数 で指定してください（受け取り: {item!r}）")
        caps[name.strip()] = int(value)
    return caps


def parse_lists(items: list[str]) -> list[QueueJob]:
    jobs: list[QueueJob] = []
    seen: set[str] = set()
    for item in items:
        label, sep, path = item.partition("=")
        if not sep or not label or not path:
            raise ValueError(f"--list は 名前=パス で指定してください（受け取り: {item!r}）")
        if label in seen:
            raise ValueError(f"--list の名前が重なっています（受け取り: {label}）")
        seen.add(label)
        jobs.extend(QueueJob.read_list(label, Path(path).expanduser(), len(jobs)))
    return jobs


def status(state: Path, lists: list[str]) -> None:
    """種類ごとの済み・失敗・回している・これからの本数と，残りの時間の目安（同じ種類の済んだ run の平均から）。"""
    events = EventLog.load(state / EVENTS)
    jobs = parse_lists(lists) if lists else []
    labels = sorted({j.label for j in jobs} | {i.split(":")[0] for i in events.started})
    total = Counter(j.label for j in jobs)
    count: dict[str, Counter[str]] = defaultdict(Counter)
    dur: dict[str, list[float]] = defaultdict(list)
    for job_id in events.started:
        label = job_id.split(":")[0]
        rc = events.ended.get(job_id)
        key = "running" if rc is None else ("done" if rc == "0" else ("unknown" if rc == "unknown" else "failed"))
        count[label][key] += 1
        if rc == "0" and job_id in events.durations:
            dur[label].append(events.durations[job_id])
    pid_file = state / PID_FILE
    qpid = int(pid_file.read_text()) if pid_file.exists() else 0
    alive = qpid and Proc.alive(qpid)
    print(f"待ち行列 pid {qpid or '-'}（{'動いている' if alive else '止まっている'}）  {state}")
    print(
        f"{'種類':<12}{'全体':>7}{'済み':>7}{'失敗':>6}{'不明':>6}{'回す':>6}{'これから':>8}{'平均[分]':>9}{'残り[本時間]':>13}"
    )
    remain_total = 0.0
    for label in labels:
        c = count[label]
        n_total = total.get(label, 0)
        todo = max(0, n_total - c["done"] - c["running"] - c["failed"] - c["unknown"]) if n_total else 0
        mean = sum(dur[label]) / len(dur[label]) if dur[label] else None
        remain = (todo + 0.5 * c["running"]) * mean / 3600 if mean else None
        remain_total += remain or 0.0
        print(
            f"{label:<12}{n_total or '-':>7}{c['done']:>7}{c['failed']:>6}{c['unknown']:>6}{c['running']:>6}{todo:>8}"
            f"{(f'{mean / 60:.1f}' if mean else '-'):>9}{(f'{remain:.0f}' if remain is not None else '-'):>13}"
        )
    print(f"残りの目安（平均が分かる種類だけ）: {remain_total:.0f} 本時間")


def kill(state: Path) -> None:
    """回している run（start があって end が無いもの）のプロセスグループに SIGTERM を送る。"""
    events = EventLog.load(state / EVENTS)
    sent = 0
    for job_id, (pid, _d, _t) in events.started.items():
        if job_id in events.ended or not Proc.alive(pid):
            continue
        try:
            os.killpg(pid, signal.SIGTERM)
            sent += 1
        except ProcessLookupError:
            pass
    print(f"SIGTERM を {sent} 個の run に送りました。待ち行列そのものは state/stop か SIGTERM で止めてください")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="待ち行列を回す")
    r.add_argument("--state", type=Path, required=True)
    r.add_argument("--list", action="append", default=[], metavar="名前=パス", required=True)
    r.add_argument("--slots", type=int, required=True)
    r.add_argument("--cap", action="append", default=[], metavar="名前=本数")
    r.add_argument("--min-free-gb", type=float, default=4.0)
    r.add_argument("--stagger", type=float, default=2.0, help="run を始める間隔の最小 [s]")
    r.add_argument("--poll", type=float, default=5.0)
    r.add_argument("--requeue", default="", help="回し直す run（failed・unknown のカンマ区切り）")
    r.add_argument("--dry-run", action="store_true", help="並ぶ順の先頭を見せて終える")
    s = sub.add_parser("status", help="進み具合を見る")
    s.add_argument("--state", type=Path, required=True)
    s.add_argument("--list", action="append", default=[], metavar="名前=パス")
    k = sub.add_parser("kill", help="回している run を全部止める")
    k.add_argument("--state", type=Path, required=True)
    args = ap.parse_args()

    state: Path = args.state.expanduser()
    if args.cmd == "status":
        status(state, args.list)
        return
    if args.cmd == "kill":
        kill(state)
        return

    requeue = {x.strip() for x in args.requeue.split(",") if x.strip()}
    if requeue - {"failed", "unknown"}:
        raise SystemExit(f"--requeue は failed・unknown のカンマ区切り（受け取り: {args.requeue!r}）")
    if args.slots < 1:
        raise SystemExit(f"--slots は 1 以上（受け取り: {args.slots}）")
    jobs = parse_lists(args.list)
    caps = parse_caps(args.cap)
    unknown_caps = set(caps) - {j.label for j in jobs}
    if unknown_caps:
        raise SystemExit(f"--cap の名前がどのリストにもありません（受け取り: {sorted(unknown_caps)}）")
    if args.dry_run:
        print(f"全 {len(jobs)} 本: " + ", ".join(f"{k} {v}" for k, v in Counter(j.label for j in jobs).items()))
        for j in jobs[:5]:
            print(f"  {j.id}: {j.command}")
        return
    state.mkdir(parents=True, exist_ok=True)
    pid_file = state / PID_FILE
    if pid_file.exists():
        old = int(pid_file.read_text() or 0)
        if old and old != os.getpid() and Proc.alive(old) and "job_queue" in Proc.cmdline(old):
            raise SystemExit(f"この状態のフォルダでは待ち行列（pid {old}）がもう動いています")
    pid_file.write_text(str(os.getpid()))
    for name in ("stop",):
        if (state / name).exists():
            print(f"注意: {state / name} があります。新しい run は始まりません", file=sys.stderr)
    queue = JobQueue(state, jobs, args.slots, caps, args.min_free_gb, args.stagger, args.poll, requeue)
    queue.run()
    queue.note(queue.summary_line())


if __name__ == "__main__":
    main()
