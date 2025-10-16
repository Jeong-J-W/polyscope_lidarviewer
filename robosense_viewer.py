# robosense_viewer.py
import time
from lidar_reader import LidarReader
from lidar_visualizer import LidarVisualizer

class RoboSenseViewerApp:
    """
    실시간 RoboSense Airy 시각화 (Polyscope 지속 창 버전)
    """

    def __init__(self, udp_ip="0.0.0.0", udp_port=6699, fps=10):
        self.reader = LidarReader(udp_ip=udp_ip, udp_port=udp_port)
        self.visualizer = LidarVisualizer("RoboSense Airy Live Cloud")
        self.fps = fps

    def run(self):
        print("▶ Starting RoboSense Airy Viewer (live mode)...")
        try:
            while True:
                xyz, intensity = self.reader.get_frame()
                self.visualizer.update(xyz, intensity)
                time.sleep(1.0 / self.fps)

        except KeyboardInterrupt:
            print("\n🛑 Viewer stopped.")


if __name__ == "__main__":
    app = RoboSenseViewerApp(udp_ip="0.0.0.0", udp_port=6699, fps=10)
    app.run()
