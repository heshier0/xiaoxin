from setuptools import setup
import os
from glob import glob
from datetime import datetime

import xml.etree.ElementTree as ET

package_name = 'slam_control'

# Read version from package.xml
tree = ET.parse('package.xml')
root = tree.getroot()
version = root.find('version').text

# Generate version file with timestamp
version_file = 'VERSION'
with open(version_file, 'w') as f:
    f.write(f"Version: {version}\n")
    f.write(f"Build Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")

setup(
    name=package_name,
    version=version,
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/'+package_name ]),
        ('share/' + package_name, ['package.xml']),
        ('../', ['VERSION']),
        
        # 包含launch目录下的所有launch文件
        (os.path.join('share', package_name, 'launch'), 
         glob('launch/*.py')),
        
        # 包含其他资源文件（如果有的话）
        (os.path.join('share', package_name, 'config'), 
         glob('config/*.*')),
        (os.path.join('share', package_name, 'params'), 
         glob('params/*.*')),
        (os.path.join('share', package_name, 'behavior_trees'), 
         glob('behavior_trees/*.*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    
    # 添加入口点，使Python节点可执行
    entry_points={
        'console_scripts': [
            'slam_control_node = slam_control.slam_control_node:main',
            'fake_localizition_node = slam_control.fake_localizition_node:main',
            'auto_docking_node = slam_control.auto_docking_node:main',
            'wheel_odom_from_foot = slam_control.wheel_odom_from_foot:main',
            'imu_gyro_bias_filter = slam_control.imu_gyro_bias_filter:main',
            'rotation_safety_filter = slam_control.rotation_safety_filter:main',
        ],
    },
)
