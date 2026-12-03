"""시뮬레이션을 conda(RoboStack) 환경에서 돌릴 때만 필요한 우회 처리.

apt 로 설치한 ROS 2 Humble(실물 LIMO 포함)에서는 아무 일도 하지 않는다.

conda 빌드의 Cartographer 에는 결함이 둘 있다.
  1. cartographer_node 가 옵션 중복 정의로 시작하자마자 죽는다.
     -> limo_sim_fix 패키지가 진입부만 고쳐 다시 빌드한 실행 파일을 쓴다.
  2. 라이브러리에 박힌 기본 설정 폴더 경로가 깨져 map_builder.lua 등을 읽지 못한다.
     -> 기본 설정 파일을 우리 설정과 같은 폴더에 모아 그 폴더 하나만 넘긴다.
"""
import glob
import os
import shutil
import tempfile

from ament_index_python.packages import PackageNotFoundError, get_package_prefix


def _fix_prefix():
    try:
        return get_package_prefix('limo_sim_fix')
    except PackageNotFoundError:
        return None


def cartographer_node_package():
    """cartographer_node 를 어느 패키지에서 실행할지."""
    return 'limo_sim_fix' if _fix_prefix() else 'cartographer_ros'


def cartographer_config_dir(our_config_dir):
    """Cartographer 에 넘길 설정 폴더. 우회가 필요 없으면 받은 폴더를 그대로 돌려준다."""
    if not _fix_prefix():
        return our_config_dir
    stock = os.path.join(os.environ.get('CONDA_PREFIX', ''), 'share', 'cartographer',
                         'configuration_files')
    if not os.path.isdir(stock):
        return our_config_dir
    merged = tempfile.mkdtemp(prefix='limo_carto_cfg_')
    for f in glob.glob(os.path.join(stock, '*.lua')):
        shutil.copy(f, merged)
    for f in glob.glob(os.path.join(our_config_dir, '*.lua')):
        shutil.copy(f, merged)   # 이름이 같으면 우리 설정이 우선
    return merged
