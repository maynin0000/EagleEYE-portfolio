from glob import glob

from setuptools import find_packages, setup

package_name = 'eagleeye_comm'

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
    # python-socketio 는 pip 으로 깐다 — rosdep 키가 없다(README).
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='관제 연동 — 차량 채널(Socket.IO) 상태 보고와 명령 수신',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'comm_node = eagleeye_comm.comm_node:main',
        ],
    },
)
