"""Verify static point-cloud packets reach the viewer plot data."""

from host.lidar_pointcloud_viewer import LidarViewer, crc8, iter_map_packets


def make_packet(sequence: int, chunk_index: int, chunk_count: int,
                direction: int, points: tuple[tuple[int, int], ...]) -> bytes:
    payload = bytearray((direction, len(points)))
    for x_mm, y_mm in points:
        payload.extend(x_mm.to_bytes(4, "little", signed=True))
        payload.extend(y_mm.to_bytes(4, "little", signed=True))

    header = bytearray(24)
    header[:4] = b"\xA5\x5A\x06\x01"
    header[4:8] = sequence.to_bytes(4, "little")
    header[8:10] = chunk_index.to_bytes(2, "little")
    header[10:12] = chunk_count.to_bytes(2, "little")
    header[22:24] = len(payload).to_bytes(2, "little")
    packet = header + payload
    packet.append(crc8(packet))
    return bytes(packet)


def test_static_cloud_packet_assembly() -> None:
    viewer = object.__new__(LidarViewer)
    viewer.static_cloud_x_m = []
    viewer.static_cloud_y_m = []
    viewer.static_cloud_sequence = -1
    viewer.static_cloud_chunk_count = 0
    viewer.static_cloud_chunks = {}
    viewer.static_cloud_direction = 0
    viewer.static_cloud_dirty = False
    viewer.static_scan_mode = False

    packets = (
        make_packet(7, 1, 2, 3, ((1200, -500),)),
        make_packet(7, 0, 2, 3, ((1800, -1000),)),
    )
    parsed = [item for packet in packets for item in iter_map_packets(bytearray(packet))]
    assert all(header["type"] == 6 for header, _ in parsed)
    viewer.apply_static_cloud_packet(*parsed[0])
    assert not viewer.static_cloud_dirty
    viewer.apply_static_cloud_packet(*parsed[1])
    assert viewer.static_cloud_x_m == [1.8, 1.2]
    assert viewer.static_cloud_y_m == [-1.0, -0.5]
    assert viewer.static_cloud_direction == 3
    assert viewer.static_cloud_dirty and viewer.static_scan_mode


if __name__ == "__main__":
    test_static_cloud_packet_assembly()
    print("viewer static cloud packet passed")
