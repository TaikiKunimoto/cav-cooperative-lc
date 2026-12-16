import csv
from datetime import datetime
import os
from typing import Any, Optional

from pydantic import BaseModel

TIME_STEP = 0.1  # [s]
TTC_THRESHOLD = 2.0  # TTCの閾値 [s]


class SimulationStatsData(BaseModel):
    total_travel_time: float = 0.0
    r_pass_total_travel_time: float = 0.0
    r_exit_total_travel_time: float = 0.0
    vehcile_speed_data: list[float] = []
    r_exit_vehicle_speed_data: list[float] = []
    r_pass_vehicle_speed_data: list[float] = []
    total_TET: float = 0.0  # Time Exposed TTC (TET) の累積値
    min_TTC: float = float("inf")  # 記録された最小TTC
    emergency_brake_count: int = 0  # 急ブレーキ回数
    mandatory_lc_total: int = 0  # 締切達成率の母数: 活性化した非回避必須LC操作の数（要求数）
    mandatory_lc_completed: int = 0  # 締切達成率の分子: うち締切までに目標レーンへ到達した数（完了数）
    mandatory_lc_collided: int = 0  # うち衝突に関与した車の操作数（安全性の参考列。完了/未完了と重なり得る）
    mandatory_lc_incomplete: int = 0  # うち締切内に完了できなかった操作数（立ち往生・締切超過。= total - completed）
    # 突発障害物の回避操作（Bシナリオ）。母数=活性化した回避操作、完了=障害物位置（=締切）を通過した数。
    # 必須LC（spawn時付与）と分けて記録し、集計側で統合達成率 (mandatory+avoidance) を計算できるようにする。
    avoidance_lc_total: int = 0
    avoidance_lc_completed: int = 0
    avoidance_lc_collided: int = 0
    avoidance_lc_incomplete: int = 0


class SimulationStatistics:
    def __init__(
        self,
        filename: str,
        output_dir: str = "simulationStatistics/statistics",
        track_deadline_achievement: bool = False,
    ):
        # track_deadline_achievement: 締切達成率（必須LC完了率）の列をCSVに出すか。提案(v2)のみ True。
        # v1(default/simple/custom)は False のままで列を出さず、既存CSVスキーマ（golden基準）をバイト不変に保つ。
        self.data = SimulationStatsData()
        # 評価スイープ用フック（環境変数）。未設定なら従来動作と完全一致（golden 不変）。
        # EVAL_OUTPUT_DIR: 出力先を一括で別ディレクトリへ集約。EVAL_OUTPUT_NAME: ファイル名を決定的に固定
        # （タイムスタンプを付けず一意名で上書き＝冪等・再開可能・並列でも衝突なし。run_sweep が解決に使う）。
        self.output_dir = os.environ.get("EVAL_OUTPUT_DIR") or output_dir
        self.track_deadline_achievement = track_deadline_achievement
        os.makedirs(self.output_dir, exist_ok=True)
        self.filename = self._create_filename(filename)
        self._create_csv_with_headers()

    def calculate_travel_time(self, route: str, departure_time: float, arrival_time: float) -> float:
        """車両ごとの走行時間を計算し、累積値を更新"""
        travel_time = arrival_time - departure_time
        self.data.total_travel_time += travel_time

        if route == "r_pass":
            self.data.r_pass_total_travel_time += travel_time
        elif route == "r_exit":
            self.data.r_exit_total_travel_time += travel_time

        return travel_time

    def _calculate_average_travel_time(self, total_travel_time: float, exit_vehicle: list[str]) -> Optional[float]:
        """全体または各グループの平均走行時間を計算"""
        if not exit_vehicle:
            return None
        return total_travel_time / len(exit_vehicle)

    def calculate_vehicle_average_speed(self, route: str, speed_history: list[float]) -> Optional[float]:
        """車両ごとに平均速度を計算し、各グループに保存"""
        if not speed_history:
            return None

        average_speed = sum(speed_history) / len(speed_history)
        self.data.vehcile_speed_data.append(average_speed)

        if route == "r_pass":
            self.data.r_pass_vehicle_speed_data.append(average_speed)
        elif route == "r_exit":
            self.data.r_exit_vehicle_speed_data.append(average_speed)

        return average_speed

    def _calculate_average_speed(self, vehicle_speed_data: list[float]) -> Optional[float]:
        """リストに蓄積された速度データから平均速度を計算"""
        if not vehicle_speed_data:
            return None
        return sum(vehicle_speed_data) / len(vehicle_speed_data)

    def _calculate_fairness_index(self, results: dict[str, Any]) -> tuple[int, int, float]:
        """
        追い越し回数と公平性指標を計算
        ・results["r_exit_departed_vehicle"] の順序とresults["r_exit_exit_vehicle"] および results["r_exit_running_vehicle"] をもとに算出
        """
        overtake_count = 0
        overtaking_vehicles = set()

        departed_order = {veh_id: i for i, veh_id in enumerate(results.get("r_exit_departed_vehicle", []))}
        combined = results.get("r_exit_exit_vehicle", []) + results.get("r_exit_running_vehicle", [])
        combined_order = {veh_id: i for i, veh_id in enumerate(combined)}

        for veh_id, dep_order in departed_order.items():
            if veh_id in combined_order:
                current_order = combined_order[veh_id]
                if current_order < dep_order:
                    overtake_count += dep_order - current_order
                    overtaking_vehicles.add(veh_id)

        fairness_index = overtake_count / len(overtaking_vehicles) if overtaking_vehicles else 0
        return overtake_count, len(overtaking_vehicles), fairness_index

    def calculate_TTC(self, distance: float, leader_speed: float, follower_speed: float) -> Optional[float]:
        """Time-to-collision (TTC) を計算し、閾値以下の場合は TET を更新"""
        relative_speed = follower_speed - leader_speed
        if relative_speed <= 0:
            return None

        ttc = distance / relative_speed

        if ttc < self.data.min_TTC:
            self.data.min_TTC = ttc

        if ttc < TTC_THRESHOLD:
            self.data.total_TET += TIME_STEP

        return ttc

    def increment_emergency_brake(self) -> None:
        """急ブレーキの回数をインクリメント"""
        self.data.emergency_brake_count += 1

    def record_deadline_achievement(self, requested: int, completed: int, collided: int, incomplete: int) -> None:
        """必須LC（非回避・活性化済み）の要求数と結果内訳を累積する（締切達成率の母数/分子）。

        達成率は completed（締切内に完了）/ requested の2指標分離方式（2026-07-24 ユーザー判断）:
        衝突は達成率に織り込まず、collided（衝突関与車の操作数。完了済みでも数える参考列）として
        別掲する。incomplete は締切内に完了できなかった数で、requested == completed + incomplete が
        常に成り立つ（成り立たない呼び出しは拒否）。collided は completed/incomplete と重なり得る。
        """
        if requested != completed + incomplete:
            raise ValueError(
                f"deadline achievement の内訳が不整合です: requested={requested} != "
                f"completed={completed} + incomplete={incomplete}"
            )
        if collided > requested:
            raise ValueError(f"衝突関与数が要求数を超えています: collided={collided} > requested={requested}")
        self.data.mandatory_lc_total += requested
        self.data.mandatory_lc_completed += completed
        self.data.mandatory_lc_collided += collided
        self.data.mandatory_lc_incomplete += incomplete

    def record_avoidance_achievement(self, requested: int, completed: int, collided: int, incomplete: int) -> None:
        """回避操作（突発障害物・活性化済み）の要求数と結果内訳を累積する（Bシナリオの達成率の母数/分子）。

        完了＝障害物位置（=締切）の通過。回避は締切位置=障害物位置のため「通過＝締切内完了」が定義から
        成り立つ（通過できない車は立ち往生か衝突）。衝突の扱いは必須LCと同じ2指標分離方式で、
        collided は参考列として別掲する。整合条件も ``record_deadline_achievement`` と同一。
        """
        if requested != completed + incomplete:
            raise ValueError(
                f"avoidance achievement の内訳が不整合です: requested={requested} != "
                f"completed={completed} + incomplete={incomplete}"
            )
        if collided > requested:
            raise ValueError(f"衝突関与数が要求数を超えています: collided={collided} > requested={requested}")
        self.data.avoidance_lc_total += requested
        self.data.avoidance_lc_completed += completed
        self.data.avoidance_lc_collided += collided
        self.data.avoidance_lc_incomplete += incomplete

    def _deadline_achievement_rate(self) -> Optional[float]:
        """締切達成率＝完了数/要求数（要求が無ければ None）。"""
        if self.data.mandatory_lc_total == 0:
            return None
        return self.data.mandatory_lc_completed / self.data.mandatory_lc_total

    def _avoidance_achievement_rate(self) -> Optional[float]:
        """回避操作の達成率＝完了数/要求数（要求が無ければ None）。"""
        if self.data.avoidance_lc_total == 0:
            return None
        return self.data.avoidance_lc_completed / self.data.avoidance_lc_total

    def deadline_summary(self) -> tuple[int, int, Optional[float]]:
        """締切達成の (要求数, 完了数, 達成率) を返す（達成率は要求が無ければ None）。表示・ログ用の公開アクセサ。"""
        return self.data.mandatory_lc_total, self.data.mandatory_lc_completed, self._deadline_achievement_rate()

    def avoidance_summary(self) -> tuple[int, int, Optional[float]]:
        """回避操作の (要求数, 完了数, 達成率) を返す（達成率は要求が無ければ None）。表示・ログ用の公開アクセサ。"""
        return self.data.avoidance_lc_total, self.data.avoidance_lc_completed, self._avoidance_achievement_rate()

    def write_mandatory_failures(self, rows: list[dict[str, Any]]) -> None:
        """未完了または衝突関与の必須LC要求の個票を `<結果CSV名>__failures.csv` に書き出す（該当ゼロなら作らない）。

        1行=1要求（車両ID・env・分類・発生/締切位置・最終状態）。ファイルが無い＝その run は
        「完了100%かつ衝突関与LC 0」、を意味させるため空ファイルは作らない。列は行 dict のキー
        （呼び出し側=V2CAV.mandatory_failure_rows が全行同一キーで構成する）。
        """
        if not rows:
            return
        stem = self.filename[: -len(".csv")] if self.filename.endswith(".csv") else self.filename
        path = stem + "__failures.csv"
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    def write_sidecar(self, suffix: str, rows: list[dict[str, Any]]) -> None:
        """任意の追加計測を `<結果CSV名><suffix>` に書き出す（行ゼロなら作らない。柱B-2 の障害物指標など）。

        メイン CSV に列を足すと全 run のスキーマが変わり既存結果とのバイト一致回帰が壊れるため、
        追加計測は sidecar に分離する。suffix は `__obstacle_summary.csv` のように二重下線始まりで統一。
        """
        if not rows:
            return
        stem = self.filename[: -len(".csv")] if self.filename.endswith(".csv") else self.filename
        with open(stem + suffix, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    def write_table(self, suffix: str, rows: list[dict[str, Any]], fieldnames: list[str]) -> None:
        """行を `<結果CSV名><suffix>` に書き出す。write_sidecar と違い、行ゼロでもヘッダだけのファイルを作る。

        「ファイルが無い＝その計測が無い版の run」と区別するため（回避の要求の個票 `__avoid_requests.csv` など）。
        行のキーが fieldnames と一致しなければ DictWriter が例外を出す（黙って欠損させない）。
        """
        stem = self.filename[: -len(".csv")] if self.filename.endswith(".csv") else self.filename
        with open(stem + suffix, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="raise")
            writer.writeheader()
            writer.writerows(rows)

    def write_mandatory_requests(self, rows: list[dict[str, Any]], fieldnames: list[str]) -> None:
        """全必須LC要求（成功含む）の個票を `<結果CSV名>__requests.csv` に書き出す（完了余裕 margin 評価用）。

        失敗個票（write_mandatory_failures）と異なり、該当ゼロでもヘッダのみのファイルを必ず作る:
        「ファイルが無い＝margin ログ未実装の旧 run」と区別し、集計側が再実行要否を判定できるようにする。
        fieldnames は呼び出し側（V2CAV.MANDATORY_REQUEST_FIELDS）が与える。行のキーと一致しなければ
        DictWriter が例外を出す（黙って欠損させない）。
        """
        stem = self.filename[: -len(".csv")] if self.filename.endswith(".csv") else self.filename
        path = stem + "__requests.csv"
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="raise")
            writer.writeheader()
            writer.writerows(rows)

    def _create_filename(self, filename: str) -> str:
        override = os.environ.get("EVAL_OUTPUT_NAME")
        if override:
            # 決定的な一意名（タイムスタンプなし）。run_sweep がパラメータを符号化して渡し、出力を確実に解決する。
            return f"{self.output_dir}/{override}.csv"
        timestamp = datetime.now().strftime("%Y%m%d_%H%M")
        path = f"{self.output_dir}/{filename}_{timestamp}.csv"
        # タイムスタンプは分単位のため、同一条件を同じ分内に再実行すると同名になり
        # 既存結果を無警告で上書きしてしまう。衝突時のみ連番を付けて回避する（非衝突時は従来と同名）。
        suffix = 2
        while os.path.exists(path):
            path = f"{self.output_dir}/{filename}_{timestamp}-{suffix}.csv"
            suffix += 1
        return path

    def _create_csv_with_headers(self) -> None:
        headers = [
            "simulation_time",
            "seed",
            "inflow_pass",
            "inflow_exit",
            "total_generated_vehicles",
            "total_departed_vehicles",
            "r_pass_departed_vehicles",
            "r_exit_departed_vehicles",
            "running_vehicles",
            "exited_vehicles",
            "canceled_vehicles",
            "traffic volume",
            "average_travel_time",
            "average_r_pass_travel_time",
            "average_r_exit_travel_time",
            "average_speed",
            "average_r_pass_speed",
            "average_r_exit_speed",
            "overtaking_count",
            "overtaking_vehicle_count",
            "fairness_index",
            "min_TTC",
            "TET",
            "total_collisions",
            "total_vehicles_involved",
            "max_tail_position",
        ]
        if self.track_deadline_achievement:
            # 提案(v2)のみ。締切達成率（必須LC完了率）= mandatory_lc_completed（衝突なし完了）/ mandatory_lc_total
            headers += [
                "mandatory_lc_total",
                "mandatory_lc_completed",
                "mandatory_lc_collided",
                "mandatory_lc_incomplete",
                "deadline_achievement_rate",
                "avoidance_lc_total",
                "avoidance_lc_completed",
                "avoidance_lc_collided",
                "avoidance_lc_incomplete",
                "avoidance_achievement_rate",
            ]
        with open(self.filename, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(headers)

    def add_result(
        self, simulation_time: float, seed: str, inflow_pass: int, inflow_exit: int, results: dict[str, Any]
    ) -> None:
        """
        シミュレーション結果を CSV に追記する
        ※ results は各種車両の情報や衝突、交通量などを含む辞書とする
        """
        overtake_count, overtaking_vehicle_count, fairness_index = self._calculate_fairness_index(results)
        row = [
            simulation_time,
            seed,
            inflow_pass,
            inflow_exit,
            results.get("total_generated_vehicle"),
            len(results.get("total_departed_vehicle", [])),
            len(results.get("r_pass_departed_vehicle", [])),
            len(results.get("r_exit_departed_vehicle", [])),
            len(results.get("running_vehicle", [])),
            len(results.get("exit_vehicle", [])),
            len(results.get("canceled_vehicle", [])),
            results.get("traffic_volume"),
            self._calculate_average_travel_time(self.data.total_travel_time, results.get("exit_vehicle", [])),
            self._calculate_average_travel_time(
                self.data.r_pass_total_travel_time, results.get("r_pass_exit_vehicle", [])
            ),
            self._calculate_average_travel_time(
                self.data.r_exit_total_travel_time, results.get("r_exit_exit_vehicle", [])
            ),
            self._calculate_average_speed(self.data.vehcile_speed_data),
            self._calculate_average_speed(self.data.r_pass_vehicle_speed_data),
            self._calculate_average_speed(self.data.r_exit_vehicle_speed_data),
            overtake_count,
            overtaking_vehicle_count,
            fairness_index,
            self.data.min_TTC,
            self.data.total_TET,
            results.get("total_collisions"),
            results.get("total_vehicles_involved"),
            results.get("max_tail_position"),
        ]
        if self.track_deadline_achievement:
            row += [
                self.data.mandatory_lc_total,
                self.data.mandatory_lc_completed,
                self.data.mandatory_lc_collided,
                self.data.mandatory_lc_incomplete,
                self._deadline_achievement_rate(),
                self.data.avoidance_lc_total,
                self.data.avoidance_lc_completed,
                self.data.avoidance_lc_collided,
                self.data.avoidance_lc_incomplete,
                self._avoidance_achievement_rate(),
            ]
        with open(self.filename, "a", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(row)
