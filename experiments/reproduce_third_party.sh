#!/usr/bin/env bash
# Reproduces the checks of public robot configurations (Section 13.3 and Appendix D of the article).
# Clones the public repositories at the commits used in the article, expands their xacro files,
# and runs experiments/v6_third_party.py on them.
#
# Usage:  bash experiments/reproduce_third_party.sh [checkout-dir]
# Needs:  git, python3 with numpy and PyYAML, and xacro (ros-jazzy-xacro, or `pip install xacro`).
# No ROS workspace has to be built: the script fakes the ament index that $(find ...) needs.
set -euo pipefail

KIN2ROS="$(cd "$(dirname "$0")/.." && pwd)"
CO="$(mkdir -p "${1:-third_party_checkout}" && cd "${1:-third_party_checkout}" && pwd)"
cd "$CO"

clone() {  # url dir branch commit
  if [ ! -d "$2/.git" ]; then git clone -q --branch "$3" "$1" "$2"; fi
  git -C "$2" checkout -q "$4"
  echo "$2 at $(git -C "$2" rev-parse --short HEAD)"
}
clone https://github.com/ros-navigation/navigation2.git                      nav2                              jazzy c704655
clone https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation.git nav2_minimal_turtlebot_simulation main  0ed2e64
clone https://github.com/ros-navigation/navigation2_tutorials.git            navigation2_tutorials             jazzy f3bd892
clone https://github.com/turtlebot/turtlebot4.git                            turtlebot4                        jazzy 7fd29fb
clone https://github.com/linorobot/linorobot2.git                            linorobot2                        jazzy f6b0bd0

# Fake ament index so that xacro resolves $(find <package>) without building anything.
rm -rf _index && mkdir -p _index/share/ament_index/resource_index/packages
find . -name package.xml -not -path "./_index/*" | while read -r px; do
  name=$(sed -n 's:.*<name>\(.*\)</name>.*:\1:p' "$px" | head -1)
  [ -n "$name" ] || continue
  touch "_index/share/ament_index/resource_index/packages/$name"
  ln -sfn "$(cd "$(dirname "$px")" && pwd)" "_index/share/$name"
done
export AMENT_PREFIX_PATH="$CO/_index${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
# Without a sourced ROS installation, give xacro a minimal ament_index_python.
if ! python3 -c "import ament_index_python" 2>/dev/null; then
  mkdir -p _index/pylib/ament_index_python
  cat > _index/pylib/ament_index_python/__init__.py <<'EOF'
import os
class PackageNotFoundError(KeyError):
    pass
def get_package_share_directory(name, print_warning=True):
    for p in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if os.path.exists(os.path.join(p, "share", "ament_index", "resource_index", "packages", name)):
            return os.path.join(p, "share", name)
    raise PackageNotFoundError(name)
EOF
  cp _index/pylib/ament_index_python/__init__.py _index/pylib/ament_index_python/packages.py
  export PYTHONPATH="$CO/_index/pylib${PYTHONPATH:+:$PYTHONPATH}"
fi

mkdir -p urdf
xacro nav2_minimal_turtlebot_simulation/nav2_minimal_tb4_description/urdf/standard/turtlebot4.urdf.xacro > urdf/tb4.urdf
cp    nav2_minimal_turtlebot_simulation/nav2_minimal_tb3_sim/urdf/turtlebot3_waffle.urdf urdf/tb3.urdf
xacro nav2_minimal_turtlebot_simulation/nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro > urdf/tb3.sdf
xacro navigation2_tutorials/sam_bot_description/src/description/sam_bot_description.urdf > urdf/sam_bot.urdf
xacro navigation2_tutorials/sam_bot_description/src/description/sam_bot_description.sdf > urdf/sam_bot.sdf
xacro linorobot2/linorobot2_description/urdf/robots/2wd.urdf.xacro > urdf/lino_2wd.urdf
xacro linorobot2/linorobot2_description/urdf/robots/mecanum.urdf.xacro > urdf/lino_mecanum.urdf

python3 "$KIN2ROS/experiments/v6_third_party.py" "$CO" --out "$CO/third_party.json"
echo
echo "Result written to $CO/third_party.json; compare with $KIN2ROS/results/third_party.json:"
python3 - "$CO/third_party.json" "$KIN2ROS/results/third_party.json" <<'EOF'
import json, sys
a, b = (json.load(open(p)) for p in sys.argv[1:3])
print("identical findings" if a == b else "findings differ")
EOF
