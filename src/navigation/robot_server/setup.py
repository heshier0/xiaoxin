from setuptools import find_packages, setup

package_name = 'robot_server'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', [
            '../../../tools/web/' + filename
            for filename in ('index.html', 'style.css', 'app.js')
        ]),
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
            'open_server = robot_server.open_server:main',
            'pose_health_diag = robot_server.pose_health_diag:main',
            'stamp_health_diag = robot_server.stamp_health_diag:main',
            'bag_recorder = robot_server.bag_recorder:main',
        ],
    },
)
