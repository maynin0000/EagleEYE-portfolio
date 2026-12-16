from glob import glob

from setuptools import find_packages, setup

package_name = 'eagleeye_control'

setup(
    name=package_name,
    version='0.1.0',
    # vendor/admodule 은 __init__.py 가 있는 보통 패키지라 find_packages 가 잡는다.
    # (__init__.py 가 없는 gRPC 생성 코드 vendor/morai 는 eagleeye_morai_io 로 옮겼다.)
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # config/cyclonedds.xml 은 일부러 빼 둔다. CYCLONEDDS_URI 로 읽히는 파일이라
        # 사람이 ~/.config/eagleeye/ 로 복사해 쓴다(README).
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='순찰차 제어 노드 — /perception/* 와 HD맵(MGeo) 기반 경로계획·제어 → /control/cmd',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # sensor_bridge · sensor_monitor 는 eagleeye_perception 으로,
            # lap_recorder 는 참값을 MORAI 에서 직접 읽어 eagleeye_morai_io 로 옮겼다.
            'control_node = eagleeye_control.control_node:main',
        ],
    },
)
