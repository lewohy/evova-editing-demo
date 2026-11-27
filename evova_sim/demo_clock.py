"""시연 연출이 쓰는 시계. 평소에는 실제 시각이고, 녹화 중에는 녹화기(recorder)가 프레임마다 넘기는 시각임.

녹화는 프레임마다 렌더링이 끝날 때까지 기다리므로 실제 시간보다 느리게 흐름.
연출(충돌체 생성 애니메이션, 타임라인을 멈춘 채 하는 카메라 이동, 3DGS 로딩 대기, 주행 시간 제한)이 이 시계를 쓰면
영상에서 원래 속도로 보임. 물리와 재생 중 카메라 연출은 타임라인 시간을 따르므로 이 시계와 상관없음.
"""

import builtins
import time

# 모듈을 다시 불러와도 녹화 중인 시각을 잃지 않도록 builtins에 둠
CLOCK_KEY = "_evova_demo_clock"


def now():
    """지금 시각 (초)."""
    t = getattr(builtins, CLOCK_KEY, None)
    return time.time() if t is None else t


def hold():
    """시계를 지금 실제 시각에서 멈춤. 그 뒤로는 advance로만 흐름."""
    setattr(builtins, CLOCK_KEY, time.time())


def advance(seconds):
    setattr(builtins, CLOCK_KEY, now() + seconds)


def release():
    """다시 실제 시각을 따름 (녹화 끝)."""
    setattr(builtins, CLOCK_KEY, None)
