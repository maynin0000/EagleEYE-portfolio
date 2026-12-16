from glob import glob

from setuptools import find_packages, setup

package_name = 'eagleeye_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='순찰 통합 실행 — 프로파일 launch(perception · common · patrol)와 실행 스크립트',
    license='Proprietary',
    tests_require=['pytest'],
    # 실행 파일이 없다. 노드는 각 패키지에 있고, 여기 launch 는 그 패키지의 launch 를 include 한다.
    entry_points={'console_scripts': []},
)
