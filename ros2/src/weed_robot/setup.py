from setuptools import find_packages, setup

package_name = 'weed_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={package_name: ['best.pt']},
    install_requires=[
        'setuptools', 'pyserial', 'numpy', 'opencv-python',
        'depthai>=3,<4', 'ultralytics',
    ],
    zip_safe=False,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "robot_state = weed_robot.robot_state:main",
            "weed_detection = weed_robot.weed_detection:main",
            "communication = weed_robot.communication:main",
        ],
    },
)
