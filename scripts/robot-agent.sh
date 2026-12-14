#!/usr/bin/env bash
# make perception・behaviors・robot-tools(NAV=1ならnav-managerも)をまとめて起動し、ログの各行に名前を付ける。
# Ctrl+Cか、どれか1つが終わると3つとも止める(launchの子が残らないよう、コンテナ内のプロセスが消えるまで待つ)。
set -u

# 名前|コンテナ|そのターゲットが立てるプロセス(launchの子も含む)を見分けるパターン
targets=(
  "perception|diegobot_perception|amr_perception|perception_container"
  "behaviors|diegobot_container|amr_behaviors|amr_manipulation|move_group"
  "robot-tools|diegobot_container|amr_robot_tools"
)
[ "${PICK:-moveit}" = vla ] && targets+=("vla-pick|diegobot_container|amr_teleop/vla_pick|lib/amr_teleop/vla_pick")
# nav-managerが起動するnav-run・nav-mapも同じパターンに当たるため、一緒に止まる。手でmake nav-mapを動かしている間は
# 二重起動の確かめで止まる(どちらもmap→odomを出す)。
[ "${NAV:-0}" = 1 ] && targets+=("nav-manager|diegobot_container|amr_navigation|lib/nav2_|slam_toolbox")

# diegobot_containerはpid: hostのため、コンテナ内のpgrepだとホストの同じ文字列を含むプロセス
# (docker compose execの手元側など)まで拾う。そのコンテナに属するプロセスだけをdocker topで選ぶ。
container_pids() {
  local container=$1 pattern=$2
  if [ "$(docker inspect -f '{{.HostConfig.PidMode}}' "$container")" = host ]; then
    docker top "$container" -eo pid,args 2>/dev/null | awk 'NR > 1' | grep -E -- "$pattern" | awk '{print $1}'
  else
    docker exec "$container" pgrep -f -- "$pattern"
  fi
}

any_left() {
  for t in "${targets[@]}"; do
    IFS='|' read -r name container pattern <<<"$t"; pattern=${t#*|*|}
    [ -n "$(container_pids "$container" "$pattern")" ] && return 0
  done
  return 1
}

signal_all() {
  local sig=$1 pids
  for t in "${targets[@]}"; do
    IFS='|' read -r name container pattern <<<"$t"; pattern=${t#*|*|}
    pids=$(container_pids "$container" "$pattern" | tr '\n' ' ')
    [ -n "${pids// }" ] && docker exec "$container" kill "-$sig" $pids 2>/dev/null
  done
}

for t in "${targets[@]}"; do
  IFS='|' read -r name container pattern <<<"$t"; pattern=${t#*|*|}
  if [ -n "$(container_pids "$container" "$pattern")" ]; then
    echo "make $name がもう動いています。同じノードが二重に立つため先に止めてください。" >&2
    exit 1
  fi
done

# TTY無しのdocker compose execは手元で止めてもコンテナ内のプロセスが残るため、コンテナ内へ直接SIGINTを送る。
stop_all() {
  trap '' INT TERM
  echo "[robot-agent] 止めています..." >&2
  signal_all INT
  # Ctrl+Cで手元のexecはすぐ終わるため、終わったかはコンテナ内のプロセスで見る。
  for _ in $(seq 30); do
    sleep 0.5
    any_left || break
  done
  signal_all KILL
  wait
  exit 0
}
trap stop_all INT TERM

for t in "${targets[@]}"; do
  name=${t%%|*}
  # TTYを3つが取り合うとCtrl+Cが1つにしか届かないため、TTY無しで動かす。
  make --no-print-directory "$name" "EXEC=$EXEC_NO_TTY -e PYTHONUNBUFFERED=1" "PICK=${PICK:-moveit}" \
    "MAP_NAME=${MAP_NAME:-myhome}" "NAV_MODE=${NAV_MODE:-navigation}" \
    > >(sed -u "s/^/[$name] /") 2>&1 &
done

wait -n
stop_all
