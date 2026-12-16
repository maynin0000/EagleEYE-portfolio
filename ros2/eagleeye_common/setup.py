from setuptools import find_packages, setup

package_name = 'eagleeye_common'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='공용 모듈 — 순찰 경로 · 방향지시 구간 · pose 변환 · DDS ParticipantIndex. ROS 노드 없음',
    license='Proprietary',
    tests_require=['pytest'],
    # 실행 파일이 없다. 노드는 각 패키지(eagleeye_control · eagleeye_decision · eagleeye_morai_io ·
    # eagleeye_perception)에 있고, 여기 모듈을 import 만 한다.
    entry_points={'console_scripts': []},
)
