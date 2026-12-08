from setuptools import setup
setup(name='limo_collision_guard', version='0.0.1', packages=['limo_collision_guard'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/limo_collision_guard']), ('share/limo_collision_guard', ['package.xml']), ('share/limo_collision_guard/config', ['config/collision_monitor_limo.yaml'])],
      install_requires=['setuptools'], zip_safe=True, entry_points={'console_scripts': ['obstacle_memory_node = limo_collision_guard.obstacle_memory_node:main']})
