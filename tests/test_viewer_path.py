"""Verify the USB path packet reaches the viewer coordinates."""

from host.lidar_pointcloud_viewer import LidarViewer, crc8, iter_map_packets


def test_path_packet() -> None:
    payload = bytearray([2])
    for x_mm, y_mm in ((-120, 250), (480, 750)):
        payload.extend(x_mm.to_bytes(4, "little", signed=True))
        payload.extend(y_mm.to_bytes(4, "little", signed=True))

    header = bytearray(24)
    header[:4] = b"\xA5\x5A\x05\x01"
    header[10:12] = (1).to_bytes(2, "little")
    header[22:24] = len(payload).to_bytes(2, "little")
    packet = header + payload
    packet.append(crc8(packet))

    parsed = list(iter_map_packets(bytearray(packet)))
    assert len(parsed) == 1 and parsed[0][0]["type"] == 5
    viewer = object.__new__(LidarViewer)
    viewer.apply_trajectory_packet(parsed[0][1], path=True)
    assert viewer.path_x_m == [-0.12, 0.48]
    assert viewer.path_y_m == [0.25, 0.75]
    assert viewer.path_dirty


if __name__ == "__main__":
    test_path_packet()
    print("viewer path packet passed")
