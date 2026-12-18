#!/usr/bin/env bash
# Run the workspace tests with the matching ROS overlay, from any directory.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if [[ ${1:-} == -h || ${1:-} == --help ]]; then
  cat <<'USAGE'
用法  ./test.sh [CTest 参数...]
  ./test.sh                         运行全部测试
  ./test.sh -N                      列出测试
  ./test.sh -L frontend             仅运行前端测试
  ./test.sh -R '^ncd_'              按名称筛选
USAGE
  exit 0
fi

if [[ ! -f devel/setup.bash || ! -s build/sa_livo/CTestTestfile.cmake ]]; then
  echo '未找到已构建的测试。请先运行 ./build.sh -DCATKIN_ENABLE_TESTING=ON' >&2
  exit 1
fi

source devel/setup.bash
export PYTHONDONTWRITEBYTECODE=1
cd build
exec ctest --output-on-failure "$@"
