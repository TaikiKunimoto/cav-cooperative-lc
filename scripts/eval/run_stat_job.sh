#!/usr/bin/env bash
# run_stat_job.sh <tag> <env> <q> <f> <seed> <set>: 統計モデル・Tc の 1 run。待ち行列（job_queue.py）のリストの 1 行から呼ぶ。
# リストは tsk181_jobs.py lists が書く（TSK-144 が lab-desktop で作った同名のスクリプトをリポジトリに移した。TSK-181）。
#   <set> は v2 の --set に渡す NAME=VALUE,...（例 "UL_DELAY=0.5,DL_DELAY=0.5"）。何も変えないときは "-"
#
# 環境変数（必須）: EVAL_TREE（評価に使う版の作業コピー。.venv を uv sync 済み），OUT（出力先）
#                   OBSTACLE（env が straight のときだけ。--obstacle の値，例 1,500,60）
# 環境変数（任意）: RUN_TIMEOUT（1 run の上限 [s]。既定 3600）
# 名前は理想通信（run_sweep.Job.name）にそろえる: <tag>__<場面>__Q<q>__f<f>__s<seed>[__obs<車線>-<位置>-<時刻>]
# 済んだ run（__meta.txt の最後が rc 0）は飛ばす。
# 回している途中でこのファイルを書き換えない（bash は走りながら読む）。評価は版を固めた作業コピーの中のものを呼ぶ。
set -u
export PATH=$HOME/.local/bin:$PATH
[ -f ~/.sumo-env ] && . ~/.sumo-env
unset VIRTUAL_ENV
tag=$1 env=$2 q=$3 f=$4 seed=$5 set=$6
: "${EVAL_TREE:?EVAL_TREE を指定する}" "${OUT:?OUT を指定する}"
scen=$env; obst=(); suffix=""
if [ "$env" = straight ]; then
  : "${OBSTACLE:?straight では OBSTACLE（--obstacle の値。例 1,500,60）を指定する}"
  scen=straight_obs; obst=(--obstacle "$OBSTACLE"); suffix="__obs${OBSTACLE//,/-}"
fi
name="${tag}__${scen}__Q${q}__f${f}__s${seed}${suffix}"
mkdir -p "$OUT"
if [ -f "$OUT/${name}__meta.txt" ] && grep -q " rc 0$" "$OUT/${name}__meta.txt"; then echo "skip $name"; exit 0; fi
setarg=(); [ "$set" != "-" ] && setarg=(--set "$set")
{
  echo "git $(git -C "$EVAL_TREE" rev-parse HEAD)"
  echo "git_dirty_lines $(git -C "$EVAL_TREE" status --porcelain | wc -l)"
  echo "set $set"
  echo "start $(date "+%F %T")"
} > "$OUT/${name}__meta.txt"
cd "$EVAL_TREE/TraCI" || exit 2
timer=(); /usr/bin/time -v true > /dev/null 2>&1 && timer=(/usr/bin/time -v -o "$OUT/${name}.time")
limit=(); command -v timeout > /dev/null && limit=(timeout -k 60 "${RUN_TIMEOUT:-3600}")
EVAL_OUTPUT_DIR=$OUT EVAL_OUTPUT_NAME=$name EVAL_NO_PLOT=1 "${timer[@]}" \
  "${limit[@]}" uv run python -m v2 "$seed" "$q" "$f" --env "$env" "${obst[@]}" --nogui "${setarg[@]}" \
  > "$OUT/${name}.log" 2>&1
rc=$?
echo "end $(date "+%F %T") rc $rc" >> "$OUT/${name}__meta.txt"
echo "done $name rc=$rc $(date +%m-%d_%H:%M)"
exit $rc
