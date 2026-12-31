# 파일 역할: 검출 노드(3-1)와 추종·촬영 노드(3-2)를 ROS 실행 파일로 등록하고 설정·런치·가중치 파일을 설치하는 설정.
from setuptools import find_packages, setup

setup(
    name='ant_detection',
    version='0.1.0',
    packages=find_packages(exclude=['test', 'tools']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/ant_detection']),
        ('share/ant_detection', ['package.xml']),
        ('share/ant_detection/config', ['config/params.yaml']),
        ('share/ant_detection/launch', ['launch/marker.launch.py']),
        ('share/ant_detection/weights', [
            'weights/ant_pose_11n.pt',
            'weights/ant_gaiter_11n.pt',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'detector_node = ant_detection.detector_node:main',
            'follower_node = ant_detection.follower_node:main',
            'amr_aruco_tracker_node = ant_detection.amr_aruco_tracker_node:main',
        ],
    },
)
