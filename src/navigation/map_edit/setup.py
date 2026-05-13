from setuptools import find_packages, setup

package_name = 'map_edit'

setup(
    name=package_name,
    version='7.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='xxx',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 使用本工作空间 map_edit 包；数据目录默认 $ROBOT_XIAOXIN_WS/maps（见 slam_control site_paths）
            'map_edit_node = map_edit.map_editor:main',
        ],
    },
)
