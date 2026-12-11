"""通信層: 路側機と車のあいだ（上り・下り）と，車と車のあいだ（車車間）のメッセージに遅延とロスを付けて届ける。

2 層構成は 3 種類のメッセージでつながる::

    上り（UPLINK）   各車 → 路側機。調停周期ごとの状態報告（位置・速度・レーン・要求）。路側機の調停はこれだけを見る。
    下り（DOWNLINK） 路側機 → 各車。調停周期ごとの割当表（どの提供車がどの要求車に譲るか）。提供車はこれで役割を知る。
    車車間（V2V）    要求車 → 周りの車。毎 step の協調メッセージ（位置・速度・鍵・自力挿入の結果）。提供車の譲り，
                     対向の 2 台の順番，任意の車線変更（移る先の車線を目指す要求車の近くへ入らない）に使う。

各チャネルは一方向の遅延（step の整数倍）と，受信者ごとに独立なロス率を持つ。受信者は，届いたメッセージのうち
最も新しいものを使い，届いてから TTL を超えたものは古いとして捨てる。どのメッセージが誰に届くかは
（シード, チャネル, 送信者, 受信者, 送信 step）のハッシュで決める。乱数列を消費しないので，交通の乱数にも，
受信の問い合わせの順番にも影響されない。

遅延 0・ロス 0（既定）では，送ったその step に必ず届く。上位層と下位層は通信層が無かったときと同じ情報で
動くので，結果は変わらない（``tests/golden`` の v2 で確かめる）。

通信シミュレータとの連携（``CommLayer.external``）では，届くかどうかと届く時刻を遅延とロス率で決めず，
通信シミュレータ（ns-3）が知らせる受信で決める。各 step の終わりに ``transmissions`` で送ったメッセージを渡し，
次の step の始めに ``receive`` で受信を受け取る。受信はその step から使えるので，最小の遅延は 1 step になる。
どのメッセージも放送として扱い，受け取った車ごとに記録する（TTL は統計モデルと同じ値を使う）。

モデルの簡略化:
    - 路側機は，車がネットワークから出たことを即時に知る（出た車の古い報告は調停に使わない）。
    - 車載センサで測る量（目標車線の前後の隙間，先行車との車間，任意の車線変更で見る各車線の前方の速さ）と，
      自車の要求は通信を通さない。
    - 同じ step に車線変更を確定した車の位置と速度（``committed``）は，その step の後の車が通信なしで知る。
"""

from collections import deque
from collections.abc import Iterable
from dataclasses import dataclass
from enum import StrEnum
import hashlib
import math
from typing import Any, Generic, TypeVar

from v2.constants import (
    COSIM_MAX_DELAY,
    DL_DELAY,
    DL_ENTRY_BYTES,
    DL_LOSS,
    DL_MSG_BYTES,
    DL_TTL,
    TIME_STEP,
    UL_DELAY,
    UL_LOSS,
    UL_MSG_BYTES,
    UL_TTL,
    V2V_DELAY,
    V2V_LOSS,
    V2V_MSG_BYTES,
    V2V_TTL,
)
from v2.layer1.priority import Key
from v2.layer1.rsu import Assignment
from v2.snapshot import Snapshot, VehObs


class Channel(StrEnum):
    """通信路の種類。"""

    UPLINK = "uplink"  # 各車 → 路側機（状態報告）
    DOWNLINK = "downlink"  # 路側機 → 各車（割当表）
    V2V = "v2v"  # 要求車 → 周りの車（協調メッセージ）


@dataclass(frozen=True)
class ChannelSpec:
    """1 つの通信路の条件（一方向遅延・ロス率・届いた情報を使い続ける時間）。"""

    delay: float  # [s] 一方向遅延。TIME_STEP の整数倍
    loss: float  # 受信者ごとに独立なロス率。0 以上 1 未満
    ttl: float  # [s] 届いてから使い続ける時間。TIME_STEP の整数倍

    def __post_init__(self) -> None:
        if self.delay < 0 or not ChannelSpec._is_step_multiple(self.delay):
            raise ValueError(f"遅延は 0 以上で {TIME_STEP} s の整数倍にしてください（受け取った値: {self.delay}）")
        if not 0.0 <= self.loss < 1.0:
            raise ValueError(f"ロス率は 0 以上 1 未満にしてください（受け取った値: {self.loss}）")
        if self.ttl < 0 or not ChannelSpec._is_step_multiple(self.ttl):
            raise ValueError(f"TTL は 0 以上で {TIME_STEP} s の整数倍にしてください（受け取った値: {self.ttl}）")

    @staticmethod
    def _is_step_multiple(value: float) -> bool:
        ratio = value / TIME_STEP
        return math.isclose(ratio, round(ratio), abs_tol=1e-6)

    @property
    def delay_steps(self) -> int:
        return round(self.delay / TIME_STEP)

    @property
    def ttl_steps(self) -> int:
        return round(self.ttl / TIME_STEP)

    @property
    def horizon_steps(self) -> int:
        """送信から何 step 後まで使われうるか（遅延 ＋ TTL）。"""
        return self.delay_steps + self.ttl_steps

    @property
    def is_ideal(self) -> bool:
        """送ったその step に必ず届くか（遅延 0・ロス 0）。"""
        return self.delay_steps == 0 and self.loss == 0.0


@dataclass(frozen=True)
class Transmission:
    """通信シミュレータに渡す 1 通の送信（放送）。"""

    msg_id: int
    channel: Channel
    sender: str  # 車の ID か CommLayer.RSU_ID
    size: int  # [byte]


@dataclass(frozen=True)
class Reception:
    """通信シミュレータが知らせた 1 件の受信（どの送信を，どの車または路側機が，送信から何 μs 後に受け取ったか）。"""

    msg_id: int
    receiver: str
    latency_us: int


class ReceptionLog:
    """通信シミュレータが知らせた受信の記録。送信（送信者と送信 step）ごとに，受け取った相手と使える step を持つ。"""

    def __init__(self) -> None:
        self._arrivals: dict[tuple[str, int], dict[str, int]] = {}

    def record(self, sender: str, sent_step: int, receiver: str, step: int) -> None:
        """受信を記録する。同じ送信を同じ相手が 2 回受け取ったときは最初の 1 回を使う。"""
        self._arrivals.setdefault((sender, sent_step), {}).setdefault(receiver, step)

    def arrival(self, sender: str, sent_step: int, receiver: str) -> int | None:
        """その送信が相手に届いて使えるようになった step。届いていなければ None。"""
        arrivals = self._arrivals.get((sender, sent_step))
        return None if arrivals is None else arrivals.get(receiver)

    def forget_before(self, step: int) -> None:
        """送信 step が ``step`` より前の記録を捨てる。"""
        for key in [key for key in self._arrivals if key[1] < step]:
            del self._arrivals[key]


P = TypeVar("P")


class LossyChannel(Generic[P]):
    """1 つの通信路。送信の履歴を持ち，受信者ごとに「今の step までに届いた最新のメッセージ」を返す。

    届くかどうかは受信者ごとにハッシュで決める（放送したメッセージを各車が独立に受け取る）。同じ step の送り直しは
    中身だけを差し替え，届くかどうかは変わらない（1 step の 1 通を，処理の順番の都合で 2 回に分けて書くため）。
    ``receptions`` を渡すと，届くかどうかと届く step を遅延とロス率の代わりにその記録で決める（通信シミュレータ連携）。
    """

    # 通信シミュレータ連携で，届くまでに許す step 数（受信は次の step に知らされるので 1 step 足す）
    EXTERNAL_MAX_DELAY_STEPS = round(COSIM_MAX_DELAY / TIME_STEP) + 1

    def __init__(self, kind: Channel, spec: ChannelSpec, seed: str, receptions: ReceptionLog | None = None) -> None:
        self.kind = kind
        self.spec = spec
        self._seed = seed
        self._receptions = receptions
        self._history: dict[str, deque[tuple[int, P]]] = {}
        self.sent = 0  # 送ったメッセージ数（送信者 × step）
        self.queries = 0  # 受信側の問い合わせ数
        self.misses = 0  # 使える情報が無かった問い合わせ数
        self.age_steps_total = 0  # 使った情報の古さ（送信から問い合わせまでの step 数）の合計
        self.received = 0  # 通信シミュレータが知らせた受信の件数（送信 × 受け取った相手）
        self.latency_us_total = 0  # その受信の遅延の合計 [μs]

    @property
    def is_external(self) -> bool:
        """届くかどうかを通信シミュレータの受信で決めるか。"""
        return self._receptions is not None

    @property
    def is_ideal(self) -> bool:
        """送ったその step に必ず届くか（遅延 0・ロス 0 の統計モデル）。通信シミュレータに任せる通信路は理想ではない。"""
        return self._receptions is None and self.spec.is_ideal

    @property
    def horizon_steps(self) -> int:
        """送信から何 step 後まで使われうるか（届くまでの遅延 ＋ TTL）。"""
        if self._receptions is None:
            return self.spec.horizon_steps
        return self.EXTERNAL_MAX_DELAY_STEPS + self.spec.ttl_steps

    def send(self, sender: str, step: int, payload: P) -> None:
        """メッセージを送る。同じ step に同じ送信者が送り直したときは中身だけを差し替える。"""
        hist = self._history.setdefault(sender, deque())
        if hist and hist[-1][0] == step:
            hist[-1] = (step, payload)
        else:
            if hist and hist[-1][0] > step:
                raise ValueError(f"送信 step が戻っています（送信者 {sender}: 前回 {hist[-1][0]}，今回 {step}）")
            hist.append((step, payload))
            self.sent += 1
        while hist and step - hist[0][0] > self.horizon_steps:
            hist.popleft()

    def sent_at(self, sender: str, step: int) -> P | None:
        """送信者がその step に送ったメッセージ（届くかどうかに関係なく送信側の記録）。"""
        hist = self._history.get(sender)
        if hist and hist[-1][0] == step:
            return hist[-1][1]
        return None

    def sent_in(self, step: int) -> list[tuple[str, P]]:
        """その step に送られたメッセージ（送信者と中身。送り直しは最後の中身）。"""
        return [(sender, hist[-1][1]) for sender, hist in self._history.items() if hist and hist[-1][0] == step]

    def record_reception(self, sender: str, sent_step: int, receiver: str, step: int, latency_us: int) -> None:
        """通信シミュレータが知らせた受信を記録する。``step`` から使える。"""
        if self._receptions is None:
            raise ValueError(f"{self.kind} は統計モデルの通信路なので，外部の受信は記録できません")
        self._receptions.record(sender, sent_step, receiver, step)
        self.received += 1
        self.latency_us_total += latency_us

    def senders(self) -> list[str]:
        """送信の記録が残っている送信者（送った順ではなく，最初に記録した順）。"""
        return list(self._history)

    def latest(self, sender: str, receiver: str, now: int, count: bool = True) -> P | None:
        """受信者に今の step までに届いたメッセージのうち最新のもの。届いてから TTL を超えたものは返さない。

        ``count`` が False のときは，問い合わせと受け取れなかった数（``stats`` の queries・misses）に数えない。
        """
        if count:
            self.queries += 1
        hist = self._history.get(sender)
        if hist:
            for sent_step, payload in reversed(hist):
                age = now - sent_step
                if age > self.horizon_steps:
                    break  # これより前の送信はさらに古い
                if self._receptions is None:
                    if age < self.spec.delay_steps or not self._delivered(sender, receiver, sent_step):
                        continue  # まだ届いていない，または届かなかった
                    arrival = sent_step + self.spec.delay_steps
                else:
                    found = self._receptions.arrival(sender, sent_step, receiver)
                    if found is None or found > now:
                        continue
                    arrival = found
                if now - arrival > self.spec.ttl_steps:
                    continue  # 届いてから TTL を超えた
                if count:
                    self.age_steps_total += age
                return payload
        if count:
            self.misses += 1
        return None

    def prune(self, now: int) -> None:
        """送信が途絶えた送信者（ネットワークを出た車など）の履歴と，古い受信の記録を捨てる。"""
        stale = [s for s, h in self._history.items() if not h or now - h[-1][0] > self.horizon_steps]
        for sender in stale:
            del self._history[sender]
        if self._receptions is not None:
            self._receptions.forget_before(now - self.horizon_steps)

    def _delivered(self, sender: str, receiver: str, sent_step: int) -> bool:
        if self.spec.loss == 0.0:
            return True
        key = f"{self._seed}|{self.kind}|{sender}|{receiver}|{sent_step}".encode()
        digest = hashlib.blake2b(key, digest_size=8).digest()
        return int.from_bytes(digest, "big") / 2**64 >= self.spec.loss

    def stats(self, prefix: str) -> dict[str, Any]:
        """集計用の行（送信数・問い合わせ数・情報が無かった割合・使った情報の平均の古さ）。

        通信シミュレータ連携では，遅延とロス率の列を空にし，受信の件数と平均の遅延を足す。
        """
        used = self.queries - self.misses
        row: dict[str, Any] = {
            f"{prefix}_delay": None if self.is_external else self.spec.delay,
            f"{prefix}_loss": None if self.is_external else self.spec.loss,
            f"{prefix}_ttl": self.spec.ttl,
            f"{prefix}_sent": self.sent,
            f"{prefix}_queries": self.queries,
            f"{prefix}_miss_rate": self.misses / self.queries if self.queries else 0.0,
            f"{prefix}_mean_age_s": self.age_steps_total * TIME_STEP / used if used else 0.0,
        }
        if self.is_external:
            row[f"{prefix}_received"] = self.received
            row[f"{prefix}_mean_latency_ms"] = self.latency_us_total / 1000 / self.received if self.received else None
        return row


@dataclass(frozen=True)
class CoopMessage:
    """要求車の協調メッセージ（車車間）。提供車の譲り，対向の 2 台の順番，任意の車線変更に使う。"""

    veh_id: str
    lane: int  # 送信時のレーン
    lane_pos: float  # 送信時の縦位置（前端）
    speed: float  # 送信時の速度
    next_lane: int  # 次の 1 段の車線変更の行き先
    deadline_pos: float  # 締切位置 D
    hold_pos: float  # 保持で止まる位置（2 回以上移る車は次の 1 段の締切）
    key: Key  # 調停の鍵（要求車が自分の要求から計算。小さいほど優先度が高い）
    accelerating: bool  # 加速車線で本線へ移る速度まで加速している途中
    front_ok: bool  # 自力挿入の判定で，目標車線の先行側の隙間が足りたか
    rear_ok: bool  # 同じく後続側の隙間が足りたか
    front_short: float  # 先行側の隙間の不足量 [m]（足りていれば 0）
    resolved: bool  # この step に車線変更を実行した
    blocked: bool = False  # 次に入る車線の前方・締切の手前に障害物がいる（障害物を越えるまで移らない）

    @property
    def id(self) -> str:
        """送信者（要求車）の ID（``V2CAV.id`` と同じ名前で引けるように）。"""
        return self.veh_id


class CommLayer:
    """1 run の通信層。上り・下り・車車間の 3 つの通信路と，路側機・各車が受け取った情報の組み立てを持つ。"""

    RSU_ID = "rsu"
    PRUNE_EVERY_STEPS = 50

    def __init__(
        self, seed: str, uplink: ChannelSpec, downlink: ChannelSpec, v2v: ChannelSpec, external: bool = False
    ) -> None:
        def log() -> ReceptionLog | None:
            return ReceptionLog() if external else None

        self.uplink: LossyChannel[VehObs] = LossyChannel(Channel.UPLINK, uplink, seed, log())
        self.downlink: LossyChannel[tuple[Assignment, ...]] = LossyChannel(Channel.DOWNLINK, downlink, seed, log())
        self.v2v: LossyChannel[CoopMessage] = LossyChannel(Channel.V2V, v2v, seed, log())
        self.step = 0
        self._last_table: tuple[Assignment, ...] = ()  # 路側機が最後に送った割当表
        # 通信シミュレータ連携: 渡した送信の ID → （通信路, 送信者, 送信 step）
        self._next_msg_id = 1
        self._in_flight: dict[int, tuple[LossyChannel[Any], str, int]] = {}
        # 通信が原因で起きたことの回数（理想通信ではすべて 0）
        self.rsu_reports_total = 0  # 路側機の調停で対象になりえた車の延べ数（走行中の車）
        self.rsu_reports_used = 0  # そのうち状態報告が届いていて調停に使えた延べ数
        self.beliefs_stale = 0  # 提供車が知っている割当が，路側機の最新の割当と違った延べ数
        self.beliefs_missing = 0  # 路側機の最新の割当を，提供車がまだ受け取っていなかった延べ数
        self.yields_no_info = 0  # 提供車が譲る相手の協調メッセージを受け取っておらず，譲れなかった延べ数
        self.yields_stale = 0  # 要求車が既に入った・要求が消えた後に，古い協調メッセージで譲った延べ数
        # 任意の車線変更で，移る先の車線を目指す要求車の近く（DLC_REQUESTER_CLEARANCE 以内）へ移った回数のうち，
        # その要求車の協調メッセージを受け取っていなかったもの（理想通信では 0）
        self.dlc_unseen_requesters = 0

    @classmethod
    def from_constants(cls, seed: str) -> "CommLayer":
        """``v2.constants``（``--set`` の上書き後）の通信条件で作る。"""
        return cls(
            seed,
            uplink=ChannelSpec(UL_DELAY, UL_LOSS, UL_TTL),
            downlink=ChannelSpec(DL_DELAY, DL_LOSS, DL_TTL),
            v2v=ChannelSpec(V2V_DELAY, V2V_LOSS, V2V_TTL),
        )

    @classmethod
    def external(cls, seed: str) -> "CommLayer":
        """届くかどうかと届く時刻を，通信シミュレータ（ns-3）が知らせる受信で決める。TTL は ``v2.constants`` の値。"""
        return cls(
            seed,
            uplink=ChannelSpec(0.0, 0.0, UL_TTL),
            downlink=ChannelSpec(0.0, 0.0, DL_TTL),
            v2v=ChannelSpec(0.0, 0.0, V2V_TTL),
            external=True,
        )

    @property
    def is_ideal(self) -> bool:
        """3 つの通信路がすべて理想（遅延 0・ロス 0）か。"""
        return self.uplink.is_ideal and self.downlink.is_ideal and self.v2v.is_ideal

    @property
    def is_external(self) -> bool:
        """通信シミュレータ連携か。"""
        return self.uplink.is_external

    def begin_step(self, sim_time: float) -> None:
        """step の始めに呼ぶ。送信・受信の時刻（step 番号）を進め，ときどき古い履歴を捨てる。"""
        step = round(sim_time / TIME_STEP)
        if step < self.step:
            raise ValueError(f"時刻が戻っています（前回 step {self.step}，今回 {step}，sim_time={sim_time}）")
        self.step = step
        if step % self.PRUNE_EVERY_STEPS == 0:
            for channel in (self.uplink, self.downlink, self.v2v):
                channel.prune(step)
            oldest = step - max(c.horizon_steps for c in (self.uplink, self.downlink, self.v2v))
            for msg_id in [m for m, (_, _, sent_step) in self._in_flight.items() if sent_step < oldest]:
                del self._in_flight[msg_id]

    # --- 通信シミュレータ連携 ---

    def transmissions(self) -> list[Transmission]:
        """この step に送ったメッセージを，通信シミュレータに渡す送信にする。step の終わりに 1 回だけ呼ぶ。"""
        out: list[Transmission] = []
        for channel in (self.uplink, self.downlink, self.v2v):
            for sender, payload in channel.sent_in(self.step):
                msg_id = self._next_msg_id
                self._next_msg_id += 1
                self._in_flight[msg_id] = (channel, sender, self.step)
                out.append(Transmission(msg_id, channel.kind, sender, CommLayer._message_bytes(channel.kind, payload)))
        return out

    def receive(self, receptions: Iterable[Reception]) -> None:
        """通信シミュレータが知らせた受信を記録する（この step から使える）。``begin_step`` の直後に呼ぶ。"""
        for r in receptions:
            entry = self._in_flight.get(r.msg_id)
            if entry is None:
                raise ValueError(f"渡していない（または古すぎる）送信 {r.msg_id} の受信を受け取りました: {r}")
            channel, sender, sent_step = entry
            channel.record_reception(sender, sent_step, r.receiver, self.step, r.latency_us)

    @staticmethod
    def _message_bytes(kind: Channel, payload: Any) -> int:
        """メッセージの大きさ [byte]。割当表は組の数に比例する。"""
        if kind is Channel.UPLINK:
            return int(UL_MSG_BYTES)
        if kind is Channel.DOWNLINK:
            return int(DL_MSG_BYTES) + int(DL_ENTRY_BYTES) * len(payload)
        return int(V2V_MSG_BYTES)

    # --- 上り（各車 → 路側機）---

    def report_states(self, local: Snapshot) -> None:
        """各車が自分の状態を路側機へ報告する（調停周期ごと）。理想通信では送らずに済ませる。"""
        if self.uplink.is_ideal:
            return
        for veh_id, obs in local.obs.items():
            self.uplink.send(veh_id, self.step, obs)

    def rsu_view(self, local: Snapshot) -> Snapshot:
        """路側機に届いている最新の状態報告から，調停に使うスナップショットを組む。

        対象は今ネットワーク上にいる車だけ（退出は即時に知る簡略化）。報告が届いていない車は含めない。
        理想通信では，届く報告が ``local`` と同じなので ``local`` をそのまま返す。
        """
        self.rsu_reports_total += len(local.obs)
        if self.uplink.is_ideal:
            self.rsu_reports_used += len(local.obs)
            return local
        received: dict[str, VehObs] = {}
        for veh_id in local.obs:  # 走行中の車の順を保つ（lane_members の同順位の並びを local と揃える）
            obs = self.uplink.latest(veh_id, self.RSU_ID, self.step)
            if obs is not None:
                received[veh_id] = obs
        self.rsu_reports_used += len(received)
        return Snapshot.assemble(received, local.sim_time, local.mainlane_edge)

    # --- 下り（路側機 → 各車）---

    def send_assignments(self, assignments: list[Assignment]) -> None:
        """路側機が割当表を放送する（調停周期ごと）。"""
        self._last_table = tuple(assignments)
        if not self.downlink.is_ideal:
            self.downlink.send(self.RSU_ID, self.step, self._last_table)

    def believed_assignments(self, active_ids: Iterable[str]) -> list[Assignment]:
        """各車が受け取っている最新の割当表から，自分が提供車になっている割当を集める（提供車が知っている割当）。

        理想通信では路側機が最後に送った割当表そのもの（順番も同じ）。それ以外では，走行中の車の順に，
        その車に届いた最新の割当表で自分が提供車になっている組を集める。届いてから TTL を超えた表は使わない。
        """
        if self.downlink.is_ideal:
            return list(self._last_table)
        latest_by_provider = {a.provider_id: a.requester_id for a in self._last_table}
        believed: list[Assignment] = []
        believing: set[str] = set()
        for veh_id in active_ids:
            table = self.downlink.latest(self.RSU_ID, veh_id, self.step)
            if table is None:
                continue
            for a in table:
                if a.provider_id == veh_id:
                    believed.append(a)
                    believing.add(veh_id)
                    if latest_by_provider.get(veh_id) != a.requester_id:
                        self.beliefs_stale += 1
                    break
        self.beliefs_missing += sum(1 for p in latest_by_provider if p not in believing)
        return believed

    # --- 車車間（要求車 → 周りの車）---

    def publish(self, message: CoopMessage) -> None:
        """要求車が協調メッセージを放送する（毎 step）。同じ step の 2 回目は中身の更新。"""
        self.v2v.send(message.veh_id, self.step, message)

    def coop_from(self, sender: str, receiver: str) -> CoopMessage | None:
        """受信者に届いている，送信者の最新の協調メッセージ。"""
        return self.v2v.latest(sender, receiver, self.step)

    def coop_received(self, receiver: str) -> list[CoopMessage]:
        """受信者に届いている協調メッセージ（送信者ごとに最新の 1 通。自分の送信は含めない）。

        理想通信では，要求を出している車は毎 step 送り，その step に届くので，今 step の送信だけを返す（今 step に
        送っていない車は要求を終えている）。それ以外では，届いてから TTL 以内の最新のものを返す（遅れて届いた
        古い内容を含みうる）。対向の順番・任意の車線変更の問い合わせで，``stats`` の queries・misses には数えない。
        """
        if self.v2v.is_ideal:
            return [m for sender, m in self.v2v.sent_in(self.step) if sender != receiver]
        out: list[CoopMessage] = []
        for sender in self.v2v.senders():
            if sender == receiver:
                continue
            message = self.v2v.latest(sender, receiver, self.step, count=False)
            if message is not None:
                out.append(message)
        return out

    def summary_row(self) -> dict[str, Any]:
        """run の終わりに sidecar CSV へ書く 1 行（通信条件と，通信が原因で起きたことの回数）。"""
        row: dict[str, Any] = {}
        row.update(self.uplink.stats("ul"))
        row.update(self.downlink.stats("dl"))
        row.update(self.v2v.stats("v2v"))
        row.update(
            {
                "rsu_report_coverage": (
                    self.rsu_reports_used / self.rsu_reports_total if self.rsu_reports_total else 1.0
                ),
                "beliefs_stale": self.beliefs_stale,
                "beliefs_missing": self.beliefs_missing,
                "yields_no_info": self.yields_no_info,
                "yields_stale": self.yields_stale,
                "dlc_unseen_requesters": self.dlc_unseen_requesters,
            }
        )
        if self.is_external:
            row["comm_model"] = "ns3"
        return row
