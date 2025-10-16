# lidar_reader.py
import numpy as np
import socket
import struct
import math

class LidarReader:
    """
    RoboSense Airy LiDAR UDP 데이터 수신 + XYZ 변환
    """

    def __init__(self, udp_ip="0.0.0.0", udp_port=6699, num_points=20000):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((udp_ip, udp_port))
        self.num_points = num_points
        print(f"Listening on UDP {udp_ip}:{udp_port}")

        # Airy (RS-LiDAR-32 등) 고정 vertical angle (단위: degree)
        self.vertical_angles = np.deg2rad([
            -25, -1, -24, 0, -23, 1, -22, 2,
            -21, 3, -20, 4, -19, 5, -18, 6,
            -17, 7, -16, 8, -15, 9, -14, 10,
            -13, 11, -12, 12, -11, 13, -10, 14
        ])

    def get_frame(self):
        """
        한 개의 UDP packet(1206 bytes)을 받아서 XYZ/intensity 반환
        """
        data, _ = self.sock.recvfrom(2048)
        return self._decode_packet(data)

    def _decode_packet(self, packet):
        """
        1206 bytes RoboSense packet → (N×3 XYZ, N×1 intensity)
        """
        BLOCK_SIZE = 100
        BLOCKS_PER_PACKET = 12
        CHANNELS_PER_BLOCK = 32

        xyz = []
        intensity = []

        for block_id in range(BLOCKS_PER_PACKET):
            base = block_id * BLOCK_SIZE

            # 0-1 byte: Azimuth (단위: 0.01도)
            azimuth_bytes = packet[base:base + 2]
            azimuth = struct.unpack_from("<H", azimuth_bytes)[0] / 100.0
            azimuth_rad = math.radians(azimuth)

            # 2~... : 32 channels data (distance + intensity)
            for channel in range(CHANNELS_PER_BLOCK):
                offset = base + 2 + channel * 3
                distance = struct.unpack_from("<H", packet, offset)[0] * 0.002  # m 단위 (2mm per unit)
                refl = packet[offset + 2]  # intensity

                vert_angle = self.vertical_angles[channel % len(self.vertical_angles)]
                x = distance * math.cos(vert_angle) * math.sin(azimuth_rad)
                y = distance * math.cos(vert_angle) * math.cos(azimuth_rad)
                z = distance * math.sin(vert_angle)

                xyz.append([x, y, z])
                intensity.append(refl)

        xyz = np.array(xyz, dtype=np.float32)
        intensity = np.array(intensity, dtype=np.float32).reshape(-1, 1)

        return xyz, intensity
