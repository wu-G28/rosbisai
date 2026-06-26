#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd "${script_dir}/.." && pwd)"
stamp="$(date '+%Y%m%d_%H%M%S')"
package_root="${project_dir}/submission/代码包"
package_name="C15_factory_rescue_ws_rebuild_source_${stamp}"
output_dir="${package_root}/${package_name}"
archive_path="${package_root}/${package_name}.tar.gz"

required_paths=(
  "README.md"
  "start.sh"
  "pytest.ini"
  "config"
  "docs"
  "scripts"
  "src"
  "tests"
  ".gitignore"
  ".gitattributes"
)

excluded_paths=(
  "build"
  "install"
  "log"
  ".pytest_cache"
  "__pycache__"
)

excluded_runtime_patterns=(
  "*/build"
  "*/install"
  "*/log"
  "*/.pytest_cache"
  "*/__pycache__"
)

echo "[C15_PACK] Project: ${project_dir}"
echo "[C15_PACK] Output:  ${output_dir}"

mkdir -p "${package_root}"

if [ -e "${output_dir}" ] || [ -e "${archive_path}" ]; then
  echo "[C15_PACK][ERROR] Output already exists: ${package_name}"
  exit 2
fi

mkdir -p "${output_dir}"

for rel in "${required_paths[@]}"; do
  src="${project_dir}/${rel}"
  if [ ! -e "${src}" ]; then
    echo "[C15_PACK][ERROR] Missing required path: ${rel}"
    exit 1
  fi
  cp -a "${src}" "${output_dir}/"
done

for rel in "${excluded_paths[@]}"; do
  if [ -e "${output_dir}/${rel}" ]; then
    echo "[C15_PACK][ERROR] Refusing to package runtime/generated path: ${rel}"
    exit 1
  fi
done

for pattern in "${excluded_runtime_patterns[@]}"; do
  find "${output_dir}" -path "${pattern}" -prune -exec rm -rf {} +
done
find "${output_dir}" -type f \( -name '*.pyc' -o -name '*.pyo' \) -delete

runtime_leftovers="$(find "${output_dir}" \( -type d \( -name build -o -name install -o -name log -o -name .pytest_cache -o -name __pycache__ \) -o -type f \( -name '*.pyc' -o -name '*.pyo' \) \) -print -quit)"
if [ -n "${runtime_leftovers}" ]; then
  echo "[C15_PACK][ERROR] Runtime/generated files remain in package: ${runtime_leftovers}"
  exit 1
fi

if [ ! -x "${output_dir}/start.sh" ]; then
  chmod +x "${output_dir}/start.sh"
fi

yaml_count="$(find "${output_dir}" -type f \( -name '*.yaml' -o -name '*.yml' \) | wc -l | tr -d ' ')"
if [ "${yaml_count}" -lt 4 ]; then
  echo "[C15_PACK][ERROR] Too few YAML config files found: ${yaml_count}"
  exit 1
fi

cat > "${output_dir}/提交前核对摘要.txt" <<EOF
C15 科目一重构版代码包

一键启动脚本:
- start.sh

关键配置:
- config/mission_params.yaml
- src/factory_mission/config/mission_params.yaml
- src/factory_vision/config/tag_map.yaml
- src/factory_vision/config/apriltag_tags_36h11.yaml
- src/factory_navigation/config/nav2_params.yaml

正式验收命令:
- 首次解压源码包后，先执行: colcon build --symlink-install
- ./start.sh --mission-demo
- ros2 run factory_bringup run_task_chain
- ros2 run factory_bringup check_mission_gates --timeout 30
- 如需现场一键自动验收，可执行: ./start.sh --acceptance

通过标准:
- FULL TASK CHAIN PASS stages=5/5
- MISSION GATES PASS visited=14/14 gates=4/4 final_state=FINISH
EOF

tar -czf "${archive_path}" -C "${package_root}" "${package_name}"
rm -rf "${output_dir}"

echo "[C15_PACK] YAML config files: ${yaml_count}"
echo "[C15_PACK] Code package archive:   ${archive_path}"
echo "[C15_PACK] Done."
