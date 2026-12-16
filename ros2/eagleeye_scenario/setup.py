from glob import glob

from setuptools import find_packages, setup

package_name = 'eagleeye_scenario'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    # 관리 페이지의 정적 파일은 모듈 옆에서 읽는다 (web/server.py 의 STATIC_DIR).
    package_data={package_name: ['web/static/*']},
    include_package_data=True,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='이상주행 시나리오 운용 — 관리 페이지 · 시뮬레이터 연동 · SUSPECT 주행',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # 관리 페이지 + 시뮬레이터 연동 + 오케스트레이션.
            'scenario_node = eagleeye_scenario.scenario_node:main',
            # SUSPECT 를 참값으로 모는 노드. 두 운용 모드 모두 이 노드가 몬다.
            'suspect_driver = eagleeye_scenario.suspect_driver_node:main',
            # 시뮬레이터·ROS 없이 관리 페이지만 띄운다 (지도·경로·설정 확인용).
            'scenario_web = eagleeye_scenario.web.server:main',
        ],
    },
)
