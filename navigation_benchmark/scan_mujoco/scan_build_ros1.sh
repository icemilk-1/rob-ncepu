#!/usr/bin/env bash
set -euo pipefail
runtime_dir="/home/icemilk/airace_scan_runtime"
mkdir -p "$runtime_dir/src" "$runtime_dir/bin" "$runtime_dir/debian_prefix/share"
printf '#!/usr/bin/python3\nfrom catkin_pkg.cli.find_pkg import main\nmain()\n' > "$runtime_dir/bin/catkin_find_pkg"
chmod +x "$runtime_dir/bin/catkin_find_pkg"
export PATH="$runtime_dir/bin:/mnt/f/airace/research/scan_catkin/bin:/usr/bin:/bin"
if [ -L "$runtime_dir/src/planner" ]; then
    unlink "$runtime_dir/src/planner"
fi
mkdir -p "$runtime_dir/src/planner"
cp -a /mnt/f/airace/research/SCAN-Planner/src/planner/. "$runtime_dir/src/planner/"
# Jammy's log4cxx requires C++17. The Noetic upstream checkout stays intact.
find "$runtime_dir/src/planner" -name CMakeLists.txt -exec sed -i 's/-std=c++14/-std=c++17/g; s/-std=c++11/-std=c++17/g' {} +
ln -sfn /mnt/f/airace/research/scan_catkin "$runtime_dir/src/catkin"
cd "$runtime_dir"
cmake_packages=()
for config_file in /usr/lib/x86_64-linux-gnu/cmake/*/*Config.cmake /usr/share/*/cmake/*Config.cmake; do
    package_dir="$(dirname "$config_file")"
    package_name="$(basename "$config_file" Config.cmake)"
    cmake_packages+=("-D${package_name}_DIR=$package_dir")
done
python3 /mnt/f/airace/research/scan_catkin/bin/catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_PREFIX_PATH=/usr '-DCMAKE_CXX_FLAGS=-include boost/bind.hpp' "${cmake_packages[@]}" -j2 > build.log 2>&1
