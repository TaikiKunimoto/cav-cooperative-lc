#!/usr/bin/env bash
# tsk181_start.sh: 本番の評価を 1 台の 1 つの待ち行列で始める（TSK-181）。リストを分ければ 2 台で分けて回せる。
#
# 使い方（評価に使う版の作業コピーの中のこのスクリプトを呼ぶ）:
#   EVAL_TREE=~/workspace/TSK-181_eval/<sha> OUT_ROOT=~/workspace/TSK-181_runs/<sha> NS3_BIN=<v2-cosim の実行ファイル> \
#     "$EVAL_TREE"/scripts/eval/tsk181_start.sh [--dry-run] [--sample N] [--slots N] [--cap 名前=本数 ...] [--only 名前,...]
#
#   --dry-run        確かめとリストの書き出しだけをして，並ぶ順を見せて終える（run は始めない）
#   --sample N       各リストから先頭を含めて等間隔に N 本だけを回す（版が決まったあとの 1 本の時間の測り直しと動作確認）。
#                    1 本が何時間もかかる ns3_cam・ns3_realjct は入れない。状態は $OUT_ROOT/queue-sample/
#   --slots N        同時に回す本数（既定 20）。回している間は $OUT_ROOT/queue/slots に数を書けば変えられる
#   --cap 名前=本数  種類の上限（既定 ns3_cam=8）。何度でも。回している間は $OUT_ROOT/queue/caps で変えられる
#   --only 名前,...  下の並べ方のうち，このリストだけを回す（並ぶ順は変えない）。ns3_ のリストを含まなければ NS3_BIN は要らない
#
# 2 台で分けるとき（例: 理想通信を Mac で，残りを lab-desktop で）は，同じ版の作業コピーで，リストが重ならないように
# 両方で --only を付けて始める。終わったら片方の $OUT_ROOT/ideal/ などを，もう片方の同じ場所に rsync で集めてから集計する。
#   Mac:         EVAL_TREE=... OUT_ROOT=... tsk181_start.sh --only ideal_all,ideal_margin --slots 6
#   lab-desktop: EVAL_TREE=... OUT_ROOT=... NS3_BIN=... tsk181_start.sh --only ns3_realjct,ns3_cam,ns3_main,stat_tc,stat_model,stat_iso,stat_ttl
#
# やること:
#   1. EVAL_TREE が clean（未コミット 0）で .venv があり，NS3_BIN・SUMO・uv が使えるかを確かめる
#   2. EVAL_TREE の tsk181_jobs.py で実行リストを $OUT_ROOT/lists/ に書く（封鎖の位置などの条件は版のコードから）
#   3. $OUT_ROOT/launch.txt に，版・ns-3 の md5・SUMO の版・リストの本数・並べ方・同時に回す本数を追記する
#   4. job_queue.py を setsid nohup で始める（状態は $OUT_ROOT/queue/。ssh を切っても止まらない）
#
# 並べ方（先に渡したリストほど先に始まる。上限に達した種類は飛ばして，次のリストから始める）:
#   ns3_realjct（3）→ ns3_cam（30。合流 Q4000 が先頭）→ ideal_all（2,570）→ ideal_margin（3,468。TSK-191 の seed 1〜3）
#   → ns3_main（770）→ stat_tc（5,510）→ stat_model（2,320）→ stat_iso（6,235）→ stat_ttl（1,595）
#   TSK-191 の seed 4〜5（ideal_margin-s45，2,312）は入れない。足すときは，同じ状態のフォルダで job_queue.py run を
#   --list ideal_margin-s45=$OUT_ROOT/lists/ideal_margin-s45.txt を最後に足して回し直す（済んだ run は飛ばし，回している run は引き取る）。
#   長い run を先に始め，1 本が数分の統計モデルの run を最後に回して，終わりの空いたコアを埋める。
#   どのリストも seed 1 から順なので，途中で止めても seed の小さい方からそろう。
#
# 様子と止め方:
#   "$EVAL_TREE"/.venv/bin/python "$EVAL_TREE"/scripts/eval/job_queue.py status --state "$OUT_ROOT"/queue
#   $OUT_ROOT/queue/ に pause（新しい run を始めない）・stop（回している run が終わったら終える）を置く
#   "$EVAL_TREE"/.venv/bin/python "$EVAL_TREE"/scripts/eval/job_queue.py kill --state "$OUT_ROOT"/queue（全部止める）
set -euo pipefail
export PATH=$HOME/.local/bin:$PATH
if [ -f ~/.sumo-env ]; then . ~/.sumo-env; fi
unset VIRTUAL_ENV
: "${EVAL_TREE:?EVAL_TREE（評価に使う版の作業コピー）を指定する}" "${OUT_ROOT:?OUT_ROOT（出力の親）を指定する}"
dry=0 sample=0 slots=20 caps=() only=""
while [ $# -gt 0 ]; do
  case $1 in
    --dry-run) dry=1; shift ;;
    --sample) sample=$2; shift 2 ;;
    --slots) slots=$2; shift 2 ;;
    --cap) caps+=(--cap "$2"); shift 2 ;;
    --only) only=$2; shift 2 ;;
    *) echo "未知の引数です: $1（期待: --dry-run・--sample N・--slots N・--cap 名前=本数・--only 名前,...）" >&2; exit 2 ;;
  esac
done

fail() { echo "止めました: $*" >&2; exit 1; }
order=(ns3_realjct ns3_cam ideal_all ideal_margin ns3_main stat_tc stat_model stat_iso stat_ttl)
if [ "$sample" -gt 0 ]; then order=(ideal_all ideal_margin ns3_main stat_tc stat_model stat_iso stat_ttl); fi
if [ -n "$only" ]; then  # 並べ方の順を保ったまま，--only に書いたリストだけを残す
  IFS=, read -r -a wanted <<< "$only"
  for w in "${wanted[@]}"; do
    case " ${order[*]} " in *" $w "*) ;; *) fail "--only の $w は並べ方にありません（期待: ${order[*]} のどれか）" ;; esac
  done
  kept=()
  for n in "${order[@]}"; do
    case ",$only," in *",$n,"*) kept+=("$n") ;; esac
  done
  order=("${kept[@]}")
fi
need_ns3=0
for n in "${order[@]}"; do case $n in ns3_*) need_ns3=1 ;; esac; done
if [ ${#caps[@]} -eq 0 ]; then  # 既定の上限は，そのリストを回すときだけ付ける（job_queue.py は無いリストの上限を受け付けない）
  case " ${order[*]} " in *" ns3_cam "*) caps=(--cap ns3_cam=8) ;; esac
fi
if [ "$need_ns3" = 1 ]; then
  : "${NS3_BIN:?NS3_BIN（v2-cosim の実行ファイル）を指定する}"
else
  NS3_BIN=${NS3_BIN:--}
fi
md5_of() { if command -v md5sum > /dev/null; then md5sum < "$1" | cut -c1-32; else md5 -q "$1"; fi; }
EVAL_TREE=$(cd "$EVAL_TREE" && pwd)
mkdir -p "$OUT_ROOT"
OUT_ROOT=$(cd "$OUT_ROOT" && pwd)
export EVAL_TREE OUT_ROOT NS3_BIN
py="$EVAL_TREE/.venv/bin/python"
[ -x "$py" ] || fail "$py がありません（EVAL_TREE で uv sync する）"
dirty=$(git -C "$EVAL_TREE" status --porcelain | wc -l | tr -d ' ')
[ "$dirty" = 0 ] || fail "EVAL_TREE に未コミットの変更が $dirty 行あります（評価運用SOP: clean な版で回す）"
[ "$need_ns3" = 0 ] || [ -x "$NS3_BIN" ] || fail "NS3_BIN（${NS3_BIN}）が実行できません"
command -v sumo > /dev/null || fail "sumo が見つかりません（~/.sumo-env か SUMO_HOME と PATH）"
command -v uv > /dev/null || fail "uv が見つかりません"
sha=$(git -C "$EVAL_TREE" rev-parse HEAD)

lists="$OUT_ROOT/lists"
(cd "$EVAL_TREE" && "$py" scripts/eval/tsk181_jobs.py lists --out "$lists")
state="$OUT_ROOT/queue"
if [ "$sample" -gt 0 ]; then
  caps=()
  state="$OUT_ROOT/queue-sample"
  mkdir -p "$lists/sample"
  for n in "${order[@]}"; do  # 先頭（同じ seed の中でいちばん重い run）から等間隔に N 本
    step=$(( $(wc -l < "$lists/$n.txt") / sample )); [ "$step" -ge 1 ] || step=1
    awk -v s="$step" -v n="$sample" '(NR - 1) % s == 0 { print; if (++c >= n) exit }' "$lists/$n.txt" > "$lists/sample/$n.txt"
  done
  lists="$lists/sample"
fi
qargs=(run --state "$state" --slots "$slots" ${caps[@]+"${caps[@]}"})
for n in "${order[@]}"; do qargs+=(--list "$n=$lists/$n.txt"); done

{
  echo "== $(date '+%F %T')$([ "$dry" = 1 ] && echo ' dry-run')$([ "$sample" -gt 0 ] && echo " sample $sample")"
  echo "eval_tree $EVAL_TREE git $sha dirty_lines $dirty"
  if [ "$need_ns3" = 1 ]; then echo "ns3_bin $NS3_BIN md5 $(md5_of "$NS3_BIN")"; else echo "ns3_bin -（ns3_ のリストなし）"; fi
  echo "sumo $( (sumo --version 2> /dev/null || true) | head -n 1)"
  echo "host $(hostname) slots $slots ${caps[*]:-}"
  for n in "${order[@]}"; do echo "list $n $(wc -l < "$lists/$n.txt" | tr -d ' ')"; done
} | tee -a "$OUT_ROOT/launch.txt"

if [ "$dry" = 1 ]; then
  "$py" "$EVAL_TREE/scripts/eval/job_queue.py" "${qargs[@]}" --dry-run
  exit 0
fi
mkdir -p "$state"
detach=(nohup)
if command -v setsid > /dev/null; then detach=(setsid nohup); fi
"${detach[@]}" "$py" "$EVAL_TREE/scripts/eval/job_queue.py" "${qargs[@]}" >> "$state/nohup.out" 2>&1 < /dev/null &
echo "始めました（pid $!，状態 ${state}）。様子: $py $EVAL_TREE/scripts/eval/job_queue.py status --state $state"
