import os
from glob import glob

from setuptools import find_namespace_packages, find_packages, setup

package_name = 'eagleeye_morai_io'

# vendor/morai 는 `__init__.py` 가 없는 PEP 420 네임스페이스 패키지라
# find_packages 가 통째로 건너뛴다. 이름을 못박아 따로 주워 담는다.
# (__pycache__ 도 디렉터리라 같이 잡히므로 뺀다.)
VENDOR_NAMESPACE = [package_name + '.vendor.morai',
                    package_name + '.vendor.morai.*']


def vendor_py_files():
    """vendor 이하의 .py 를 전부 설치 목록에 넣는다.

    `vendor/morai` 는 MORAI gRPC protobuf 생성 코드인데 **`__init__.py` 가 없다**
    (PEP 420 네임스페이스 패키지). 그래서 find_packages 가 못 잡고,
    `package_data={'...': ['vendor/**/*.py']}` 도 못 잡는다 — setuptools 의
    package_data 글롭은 재귀가 아니라 `**` 가 한 단계로만 풀린다(제어 패키지에 있던 때
    설치본 실측: vendor 아래에 admodule 만 들어갔다).

    그 결과가 고약하다. 노드는 멀쩡히 뜨는데 `sim_bootstrap` 의
    `from morai.actor import ...` 가 ImportError 로 떨어져 제어권 인수·시뮬
    Start 가 전부 실패한다. 진짜 원인인 'gRPC 모듈 없음' 경고는 기동 직후 한 번
    스치고 스크롤 위로 사라진다.

    고치는 방법은 위 VENDOR_NAMESPACE(find_namespace_packages)다. 이 함수는
    그 위에 덧대는 안전망이다 — 두 경로 모두 같은 파일을 같은 자리에 복사하므로
    한쪽만 동작해도 결과가 같다. 목록을 직접 훑어 만들기 때문에 새 protobuf 가
    들어와도 손댈 곳이 없다.
    """
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), package_name)
    found = []
    for dirpath, dirnames, filenames in os.walk(os.path.join(root, 'vendor')):
        dirnames[:] = [d for d in dirnames if d != '__pycache__']
        for name in filenames:
            if name.endswith('.py'):
                found.append(os.path.relpath(
                    os.path.join(dirpath, name), root).replace(os.sep, '/'))
    return sorted(found)


setup(
    name=package_name,
    version='0.1.0',
    packages=(find_packages(exclude=['test'])
              + find_namespace_packages(include=VENDOR_NAMESPACE,
                                        exclude=['*__pycache__*'])),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    # vendor/morai 는 __init__.py 가 없는 네임스페이스 패키지라 파일로도 실어 보낸다
    # (위 vendor_py_files 주석 참고).
    package_data={package_name: vendor_py_files()},
    include_package_data=True,
    # grpcio · protobuf 는 pip 으로 깐다 — rosdep 키가 없다(README).
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='MORAI 전송 경계 — 제어권 인수·반납 · 주행 명령 송신 · 참값 정규화',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # /control/cmd → MORAI. 제어권 인수 · 반납과 참값 중계도 한다.
            'morai_io_node = eagleeye_morai_io.morai_io_node:main',
            # 주행 검증 기록기. 구독만 하므로 주행과 동시에 띄워도 제어에 영향이 없다.
            'lap_recorder = eagleeye_morai_io.lap_recorder:main',
        ],
    },
)
