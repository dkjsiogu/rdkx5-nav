#!/usr/bin/env bash
# 在装了 ROS2 Humble + Nav2 的环境里 (本机用 tools/ros2_test.sh 起容器): 编适配包, 用假的 ROS2
# 传感器和底盘跑几组导航。可以只跑指定的组: run_bridge_test.sh builtin nav2 control localization
#   builtin       ros2 驱动 + 自带导航模块
#   nav2          ros2 驱动 + nav2 模块 (slam_toolbox 在线建图), 结束前存图
#   control       对照: nav2 模块但不用深度相机 -> 应该撞上低矮障碍
#   localization  nav2 模块在上一组存的图上用 AMCL 定位导航
#   backstop      代价地图故意不吃低矮障碍 -> Nav2 会往盒子上开, 应该被框架安全层挡住
#   fault         走到一半把 Nav2 和 slam_toolbox 全部强杀 -> 应该很快停车
set -eo pipefail
root="$(cd "$(dirname "$0")/../../.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$root"
logs="$root/build/ros2-test-log"
mkdir -p "$logs"
MAKEFLAGS=-j3 colcon --log-base build/ros2-log build --base-paths adapters/ros2 --build-base build/ros2 \
  --install-base build/ros2-install --cmake-args -DCMAKE_BUILD_TYPE=Release >"$logs/build.log" 2>&1 ||
  { tail -40 "$logs/build.log"; exit 1; }
grep -iE "warning" "$logs/build.log" | head -5 || true
source build/ros2-install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
groups=("$@")
[ ${#groups[@]} -gt 0 ] || groups=(builtin nav2 control localization backstop fault)
failed=0

# case <组名> <秒> <期望: pass|collide|safe|stop> <配置> <launch 参数, 空串=不起 Nav2> [主程序参数...]
run_case() {
  local name=$1 seconds=$2 expect=$3 config=$4 launch=$5
  shift 5
  local nav=""
  if [ -n "$launch" ]; then
    # shellcheck disable=SC2086
    setsid ros2 launch rdk_ros2_bridge nav.launch.py $launch >"$logs/$name.nav.log" 2>&1 &
    nav=$!
    sleep 3
  fi
  python3 adapters/ros2/test/fake_ros_sensors.py config/sim/mixed.ini "$seconds" >"$logs/$name.fake.log" 2>&1 &
  local fake=$!
  sleep 1
  ros2 run rdk_ros2_bridge rdk_robot_ros2 -c "$config" --goal 5.4 0 --duration $((seconds - 4)) "$@" \
    >"$logs/$name.robot.log" 2>&1 &
  local robot=$!
  if [ "$name" = nav2 ]; then
    sleep $((seconds - 10))
    python3 - <<'PY' >>"$logs/$name.fake.log" 2>&1 || true
import urllib.request
r = urllib.request.Request("http://127.0.0.1:8080/save", method="POST", headers={"X-RDK": "1"})
print("save:", urllib.request.urlopen(r, timeout=5).read().decode())
PY
  fi
  if [ "$expect" = stop ]; then
    sleep 12
    killed=$(date +%s.%N)
    kill -KILL -- -$nav 2>/dev/null || true
  fi
  local code=0
  wait $fake || code=$?
  wait $robot || true
  if [ -n "$nav" ]; then
    kill -INT -- -$nav 2>/dev/null || true
    for _ in $(seq 40); do kill -0 $nav 2>/dev/null || break; sleep 0.25; done
    kill -KILL -- -$nav 2>/dev/null || true
    wait $nav 2>/dev/null || true
  fi
  echo "== $name"
  grep -E "导航模块|目标|到达|失败|停车: |地图已保存|地图保存失败|错误|掉线" "$logs/$name.robot.log" | cut -c1-220 | tail -6
  grep -E "RESULT|save:|Error" "$logs/$name.fake.log" | tail -3
  local ok=1
  case $expect in
    pass) [ $code -eq 0 ] && grep -q "到达" "$logs/$name.robot.log" || ok=0 ;;
    collide) grep -qE "collisions=[1-9]" "$logs/$name.fake.log" || ok=0 ;;
    safe) grep -qE "collisions=0 " "$logs/$name.fake.log" || ok=0 ;;
    stop) python3 - "$logs/$name.fake.log" "$killed" <<'PY' || ok=0 ;;
import math, sys
rows = [tuple(map(float, l.split()[1:5])) for l in open(sys.argv[1]) if l.startswith("STATE")]
killed = float(sys.argv[2])
before = [r for r in rows if r[0] <= killed][-1]
after = [r for r in rows if r[0] > killed]
moving = [r for r in after if abs(r[3]) > 0.01]
stop_after = (moving[-1][0] - killed) if moving else 0.0
distance = math.hypot(after[-1][1] - before[1], after[-1][2] - before[2])
print(f"强杀时车速 {before[3]:.2f} m/s, 之后 {stop_after:.2f} s 停住, 又走了 {distance:.2f} m")
sys.exit(0 if before[3] > 0.05 and stop_after < 1.5 and distance < 0.35 else 1)
PY
  esac
  if [ $ok -eq 1 ]; then echo "-- $name 通过"; else echo "-- $name 不通过"; failed=1; fi
}

here=adapters/ros2/test
for g in "${groups[@]}"; do
  case $g in
    builtin) run_case builtin 45 pass $here/bridge.ini "" ;;
    nav2)
      rm -f "$logs"/map.pgm "$logs"/map.yaml
      run_case nav2 75 pass $here/bridge_nav2.ini "mode:=slam" --set dashboard.port=8080 \
        --set dashboard.map_prefix="$logs/map" ;;
    control)
      run_case control 60 collide $here/bridge_nav2.ini "mode:=slam obstacle_layer:=false" \
        --set robot.low_obstacle=false ;;
    backstop)
      run_case backstop 50 safe $here/bridge_nav2.ini "mode:=slam obstacle_layer:=false" ;;
    fault)
      run_case fault 30 stop $here/bridge_nav2.ini "mode:=slam"
      grep -q "目标作废" "$logs/fault.robot.log" || { echo "-- fault 不通过: 掉线后目标没有作废"; failed=1; } ;;
    localization)
      if [ -f "$logs/map.yaml" ]; then
        run_case localization 75 pass $here/bridge_nav2.ini "mode:=localization map:=$logs/map.yaml" \
          --set robot.mode=localization
      else
        echo "-- localization 跳过: 没有 nav2 组存下的地图"; failed=1
      fi ;;
    *) echo "不认识的组: $g"; exit 2 ;;
  esac
done
echo "适配层测试退出码 $failed"
exit $failed
