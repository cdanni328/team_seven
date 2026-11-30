from glob import glob

from setuptools import setup

package_name = 'lane_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.tools'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team_seven',
    maintainer_email='todo@todo.todo',
    description='카메라 차선 인식 (HSV + BEV + 2차 곡선)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'lane_perception_node = lane_perception.node:main',
        'hsv_tuner = lane_perception.tools.hsv_tuner:main',
        'bev_calibrator = lane_perception.tools.bev_calibrator:main',
        'bev_view = lane_perception.tools.bev_view:main',
    ]},
)
