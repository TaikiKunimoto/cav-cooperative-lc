"""通信シミュレータ（ns-3）との閉ループ連携の接続。

SUMO は v2 が ``--num-clients 2`` で起動し，ns-3（``cosim/ns3/v2-cosim.cc``）が 2 番目の TraCI クライアントとして
同じ SUMO に繋ぐ（命令の順番は v2 が 1，ns-3 が 2）。v2 と ns-3 は，この TCP 接続で毎 step 次をやり取りする::

    ns-3 → v2:  R <step> <m>，続いて m 行の "<msg_id> <receiver> <latency_us>"（前の step までに送った分の受信）
    v2 → ns-3:  T <step> <n>，続いて n 行の "<msg_id> <channel> <sender> <size>"（この step に送る分）
    v2 → ns-3:  Q（終わり）

SUMO は各 step で，順番 1 の v2 の命令を v2 が simulationStep を送るまで受け，それから ns-3 の命令を受ける。
互いに待ち合わないよう，次の順で受け渡す（step s は SUMO の時刻 s × TIME_STEP）::

    v2:   simulationStep で s になる → R s を読む → 制御（TraCI）→ T s を送る → simulationStep
    ns-3: R s を送ってから simulationStep で s になる → TraCI の問い合わせ（v2 が s を終えるまで待つ）
          → T s を読んで無線で送る → 無線を 1 step 分進める → R s+1 を送る → simulationStep

ns-3 は SUMO への問い合わせより前に R を送るので，v2 は R を待ちながら SUMO を止めない。受信は送信の次の step に
使えるようになる（最小の遅延は 1 step）。
"""

import socket
from typing import BinaryIO

from v2.comm import Channel, Reception, Transmission


class Ns3Link:
    """ns-3（v2-cosim）との TCP 接続。v2 が待ち受け，ns-3 が繋いでくる。"""

    def __init__(self, server: socket.socket) -> None:
        self._server: socket.socket | None = server
        self._conn: socket.socket | None = None
        self._reader: BinaryIO | None = None
        self.port: int = server.getsockname()[1]

    @classmethod
    def listen(cls, port: int) -> "Ns3Link":
        """``port`` で待ち受ける（SUMO を起動する前に呼ぶ。ns-3 はこの port と SUMO の port の両方に繋いでくる）。"""
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", port))
        server.listen(1)
        return cls(server)

    def accept(self, timeout: float) -> None:
        """ns-3 の接続を受け入れる。``timeout`` 秒以内に繋いでこなければ失敗にする。"""
        if self._server is None:
            raise RuntimeError("ns-3 の接続は受け入れ済みです")
        self._server.settimeout(timeout)
        try:
            conn, _ = self._server.accept()
        except TimeoutError as e:
            raise RuntimeError(f"ns-3 が {timeout} s 以内に繋いできませんでした（port {self.port}）") from e
        finally:
            self._server.close()
            self._server = None
        conn.settimeout(None)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._conn = conn
        self._reader = conn.makefile("rb")

    def receive(self, step: int) -> list[Reception]:
        """ns-3 が知らせる受信を受け取る（SUMO の step ``step`` を進めた直後に呼ぶ）。"""
        head = self._read_line().split()
        if len(head) != 3 or head[0] != "R":
            raise RuntimeError(f"ns-3 から想定外の行を受け取りました: {' '.join(head)!r}（期待: 'R <step> <m>'）")
        if int(head[1]) != step:
            raise RuntimeError(f"ns-3 と step がずれています（ns-3: {head[1]}，v2: {step}）")
        receptions: list[Reception] = []
        for _ in range(int(head[2])):
            fields = self._read_line().split()
            if len(fields) != 3:
                raise RuntimeError(f"ns-3 から想定外の受信の行を受け取りました: {' '.join(fields)!r}")
            receptions.append(Reception(int(fields[0]), fields[1], int(fields[2])))
        return receptions

    def transmit(self, step: int, transmissions: list[Transmission]) -> None:
        """この step に送るメッセージを ns-3 に渡す（次の SUMO の step を進める前に呼ぶ）。"""
        lines = [f"T {step} {len(transmissions)}"]
        for t in transmissions:
            if not t.sender or any(c.isspace() for c in t.sender):
                raise ValueError(f"送信者の ID に空白は使えません: {t.sender!r}")
            if not isinstance(t.channel, Channel):
                raise ValueError(f"通信路の種類が不正です: {t.channel!r}")
            lines.append(f"{t.msg_id} {t.channel.value} {t.sender} {t.size}")
        self._connection().sendall(("\n".join(lines) + "\n").encode())

    def close(self) -> None:
        """終わりを知らせて切る。ns-3 は次の step でこれを読んで止まる。"""
        if self._conn is None:
            return
        try:
            self._conn.sendall(b"Q\n")
        except OSError:
            pass  # ns-3 が先に終わっていた
        if self._reader is not None:
            self._reader.close()
        self._conn.close()
        self._conn = None
        self._reader = None

    def _connection(self) -> socket.socket:
        if self._conn is None:
            raise RuntimeError("ns-3 とまだ繋がっていません（accept の前か，close の後です）")
        return self._conn

    def _read_line(self) -> str:
        if self._reader is None:
            raise RuntimeError("ns-3 とまだ繋がっていません（accept の前か，close の後です）")
        raw = self._reader.readline()
        if not raw:
            raise RuntimeError("ns-3 との接続が切れました（ns-3 が途中で終了した可能性があります。ns-3 のログを確認）")
        return raw.decode().rstrip("\n")
