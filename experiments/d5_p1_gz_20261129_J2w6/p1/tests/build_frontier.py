"""기존 CMake 플래그로 독립 Frontier 실행 파일을 빌드한다. 설치·ROS 초기화 없음."""
from pathlib import Path
import shlex
import subprocess
import sys

repo = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve()
out.mkdir(parents=True, exist_ok=False)
candidate = Path(__file__).resolve().parents[1] / 'candidate/frontier'
tree = repo / 'capstone_ws/src/m-explore-ros2/explore'
build = repo / 'capstone_ws/build/explore_lite/CMakeFiles/explore.dir'
flags = [f'-I{candidate}/include']
for line in (build / 'flags.make').read_text().splitlines():
    if line.startswith(('CXX_DEFINES =', 'CXX_INCLUDES =', 'CXX_FLAGS =')):
        flags += shlex.split(line.split('=', 1)[1])
objects = {}
for name in ('costmap_client', 'frontier_search', 'explore'):
    source = tree / f'src/{name}.cpp' if name == 'frontier_search' else candidate / f'{name}.cpp'
    obj = out / f'{name}.o'
    subprocess.run(['nice', '-n', '10', '/usr/bin/c++', *flags, '-std=gnu++17',
                    '-c', str(source), '-o', str(obj)], check=True)
    objects[f'CMakeFiles/explore.dir/src/{name}.cpp.o'] = str(obj)
args = [objects.get(arg, arg) for arg in shlex.split((build / 'link.txt').read_text())]
args[args.index('-o') + 1] = str(out / 'explore')
subprocess.run(['nice', '-n', '10', *args], check=True)
print('PASS C++ compile and link, no package installation')
