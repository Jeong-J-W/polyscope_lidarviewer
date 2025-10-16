# lidar_visualizer.py
import polyscope as ps
import numpy as np


class LidarVisualizer:
    def __init__(self, title="RoboSense Airy Viewer"):
        ps.init()
        ps.set_up_dir("z_up")
        ps.set_ground_plane_mode("shadow_only")
        self.title = title
        self.cloud = None
        self.frame_count = 0

    def update(self, xyz: np.ndarray, intensity: np.ndarray = None):
        """
        점 개수가 바뀌면 자동으로 다시 등록
        """
        # 포인트 개수 변화 감지
        if self.cloud is None or len(xyz) != self.cloud.n_points:
            ps.remove_all_structures()
            self.cloud = ps.register_point_cloud(self.title, xyz)
            if intensity is not None:
                intensity = np.ravel(intensity).astype(float)
                self.cloud.add_scalar_quantity("intensity", intensity, cmap="viridis", enabled=True)
        else:
            # 좌표 및 색상 업데이트
            self.cloud.update_point_positions(xyz)
            if intensity is not None:
                intensity = np.ravel(intensity).astype(float)
                self.cloud.add_scalar_quantity("intensity", intensity, cmap="viridis", enabled=True)

        ps.frame_tick()
        self.frame_count += 1
