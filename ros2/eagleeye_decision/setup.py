from glob import glob

from setuptools import find_packages, setup

package_name = 'eagleeye_decision'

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
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='순찰차 판단 노드 — 순찰 상태 머신 · 경로 이탈·과속 ABORT',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'decision_node = eagleeye_decision.decision_node:main',
        ],
    },
)
