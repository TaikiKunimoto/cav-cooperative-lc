#!/usr/bin/env bash
# run_ns3_job.sh <env> <q> <f> <seed>: 通信の評価（ns-3 と連携）の 1 run。待ち行列（job_queue.py）のリストの 1 行から呼ぶ。
# リストは tsk181_jobs.py lists が書く（TSK-144 が lab-desktop で作った同名のスクリプトをリポジトリに移した。TSK-181）。
#
# 環境変数（必須）: EVAL_TREE（評価に使う版の作業コピー。.venv を uv sync 済み），NS3_BIN（v2-cosim の実行ファイル），OUT（出力先）
#                   OBSTACLE（env が straight のときだけ。--obstacle の値，例 1,500,60）
# 環境変数（任意）: POOL_SIZE（予備のノードの数。既定 200。実在の JCT は 400），NS3_EXTRA（基準に足す ns-3 の引数。例 "--ns3-arg camHz=10"），
#                   TAG（名前の method の部分。既定 v2-ns3），SET（v2 の --set。例 "COOP_YIELD=0,POSITION_ORDER=1"），
#                   RUN_TIMEOUT（1 run の上限 [s]。既定 86400），NS3_DIR（ns-3-dev。既定 ~/sim/ns3-v2x/ns-3-dev）
# 名前は理想通信（run_sweep.Job.name）にそろえる: <TAG>__<場面>__Q<q>__f<f>__s<seed>[__obs<車線>-<位置>-<時刻>]
# 済んだ run（__run.json の status が ok）は飛ばす。上限は run_cosim の --timeout で，止めると v2・ns-3・SUMO も止まる。
# 回している途中でこのファイルを書き換えない（bash は走りながら読む）。評価は版を固めた作業コピーの中のものを呼ぶ。
set -u
export PATH=$HOME/.local/bin:$PATH
[ -f ~/.sumo-env ] && . ~/.sumo-env
unset VIRTUAL_ENV
env=$1 q=$2 f=$3 seed=$4
: "${EVAL_TREE:?EVAL_TREE を指定する}" "${NS3_BIN:?NS3_BIN を指定する}" "${OUT:?OUT を指定する}"
TAG=${TAG:-v2-ns3}
scen=$env; obst=(); suffix=""
if [ "$env" = straight ]; then
  : "${OBSTACLE:?straight では OBSTACLE（--obstacle の値。例 1,500,60）を指定する}"
  scen=straight_obs; obst=(--obstacle "$OBSTACLE"); suffix="__obs${OBSTACLE//,/-}"
fi
name="${TAG}__${scen}__Q${q}__f${f}__s${seed}${suffix}"
mkdir -p "$OUT"
if [ -f "$OUT/${name}__run.json" ] && grep -q '"status": "ok"' "$OUT/${name}__run.json"; then echo "skip $name"; exit 0; fi
# 基準の無線の設定（12/14 に決めた値。v2-cosim.cc の既定と同じだが，run の記録に残るように明示する）
BASE=(--ns3-arg centralFrequencyBandSl=5.915e9 --ns3-arg bandwidthBandSl=200 --ns3-arg numerologyBwpSl=1
      --ns3-arg slSubchannelSize=10 --ns3-arg enableSensing=true --ns3-arg ReservationPeriod=100
      --ns3-arg slMaxTxTransNumPssch=2 --ns3-arg enableChannelRandomness=true --ns3-arg txPower=23
      --ns3-arg poolSize=${POOL_SIZE:-200} --ns3-arg slRxResyncGapMs=1000 --ns3-arg rsuAltitude=5
      --ns3-arg bearerMode=perKindDest --ns3-arg uplinkPhase=true --ns3-arg v2vPhase=true --ns3-arg allocateWholeTb=true --ns3-arg RngRun=$seed)
{
  echo "git $(git -C "$EVAL_TREE" rev-parse HEAD)"
  echo "git_dirty_lines $(git -C "$EVAL_TREE" status --porcelain | wc -l)"
  echo "ns3_bin $NS3_BIN md5 $(md5sum < "$NS3_BIN" | cut -c1-32)"
  echo "pool ${POOL_SIZE:-200} set ${SET:-} extra ${NS3_EXTRA:-}"
  echo "start $(date '+%F %T')"
} > "$OUT/${name}__meta.txt"
cd "$EVAL_TREE" || exit 2
setarg=(); [ -n "${SET:-}" ] && setarg=(--set "$SET")
timer=(); /usr/bin/time -v true > /dev/null 2>&1 && timer=(/usr/bin/time -v -o "$OUT/${name}.time")
# shellcheck disable=SC2086
"${timer[@]}" uv run python scripts/cosim/run_cosim.py --env "$env" --seed "$seed" --inflow "$q" \
  --mlc "$f" --name "$name" --out "$OUT" --ns3-bin "$NS3_BIN" --ns3-dir "${NS3_DIR:-$HOME/sim/ns3-v2x/ns-3-dev}" \
  --timeout "${RUN_TIMEOUT:-86400}" "${obst[@]}" "${setarg[@]}" "${BASE[@]}" ${NS3_EXTRA:-} \
  > "$OUT/${name}__runner.out" 2>&1
rc=$?
echo "end $(date '+%F %T') rc $rc" >> "$OUT/${name}__meta.txt"
echo "done $name rc=$rc $(date +%m-%d_%H:%M)"
exit $rc
