import polyscope as ps
import numpy as np

ps.init()
N = 1000
xyz = np.random.rand(N, 3)
intensity = np.random.rand(N)

# 포인트 클라우드 등록
cloud = ps.register_point_cloud("test cloud", xyz)

# intensity를 scalar field로 등록 → Polyscope가 자동 색상맵 적용
cloud.add_scalar_quantity("intensity", intensity, cmap="viridis", enabled=True)
ps.show()
