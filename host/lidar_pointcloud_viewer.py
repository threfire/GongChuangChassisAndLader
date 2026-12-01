"""LD-D500 USB CDC occupancy-grid viewer."""

import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Iterator

import numpy as np
import serial
from serial.tools import list_ports

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.patches import Polygon


USB_MAGIC = b"\xA5\x5A"
USB_HEADER_SIZE = 24
USB_MAP_PAYLOAD_SIZE = 1024
MAP_SIZE = 200
MAP_RESOLUTION_M = 0.03
MAP_BYTES = MAP_SIZE * MAP_SIZE
MAP_CHUNK_COUNT = (MAP_BYTES + USB_MAP_PAYLOAD_SIZE - 1) // USB_MAP_PAYLOAD_SIZE
INITIAL_VIEW_RANGE_M = 3.0
DRAW_INTERVAL_S = 0.1
STATS_RECORD_SIZE = 24
TRAJECTORY_POINT_SIZE = 8
OBSTACLE_POINT_SIZE = 8
STATIC_CLOUD_POINT_SIZE = 8
STATIC_CLOUD_HEADER_SIZE = 2
STATIC_CLOUD_POINTS_PER_PACKET = (USB_MAP_PAYLOAD_SIZE - STATIC_CLOUD_HEADER_SIZE) // STATIC_CLOUD_POINT_SIZE
STATIC_DIRECTIONS = ("左前", "右前", "左后", "右后")
GOAL_COMMAND_TYPE = 0x10
GOAL_COMMAND_VERSION = 0x01


def crc8(data: bytes) -> int:
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = ((value << 1) ^ 0x4D) & 0xFF if value & 0x80 else (value << 1) & 0xFF
    return value


def iter_map_packets(buffer: bytearray) -> Iterator[tuple[dict[str, int], bytes]]:
    while True:
        header_index = buffer.find(USB_MAGIC)
        if header_index < 0:
            if buffer[-1:] == USB_MAGIC[:1]:
                del buffer[:-1]
            else:
                buffer.clear()
            return
        if header_index:
            del buffer[:header_index]
        if len(buffer) < USB_HEADER_SIZE:
            return

        payload_size = int.from_bytes(buffer[22:24], "little")
        if (buffer[2] not in (1, 2, 3, 4, 5, 6) or buffer[3] != 1 or payload_size == 0 or
                payload_size > USB_MAP_PAYLOAD_SIZE):
            del buffer[0]
            continue
        packet_size = USB_HEADER_SIZE + payload_size + 1
        if len(buffer) < packet_size:
            return
        packet = bytes(buffer[:packet_size])
        del buffer[:packet_size]
        if crc8(packet[:-1]) != packet[-1]:
            continue
        yield (
            {
                "type": packet[2],
                "sequence": int.from_bytes(packet[4:8], "little"),
                "chunk_index": int.from_bytes(packet[8:10], "little"),
                "chunk_count": int.from_bytes(packet[10:12], "little"),
                "origin_x_mm": int.from_bytes(packet[12:16], "little", signed=True),
                "origin_y_mm": int.from_bytes(packet[16:20], "little", signed=True),
                "yaw_mrad": int.from_bytes(packet[20:22], "little", signed=True),
            },
            packet[USB_HEADER_SIZE:-1],
        )


class LidarViewer:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("LD-D500 SLAM 地图")
        self.root.geometry("960x800")
        self.root.minsize(660, 540)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        self.serial_port: serial.Serial | None = None
        self.port_names: dict[str, str] = {}
        self.rx_buffer = bytearray()
        self.map_values = np.zeros((MAP_SIZE, MAP_SIZE), dtype=np.uint8)
        self.map_pending = bytearray(MAP_BYTES)
        self.map_sequence = -1
        self.map_chunk_count = 0
        self.map_chunks: set[int] = set()
        self.map_pending_origin_x_m = -INITIAL_VIEW_RANGE_M
        self.map_pending_origin_y_m = -INITIAL_VIEW_RANGE_M
        self.map_pending_yaw_rad = 0.0
        self.map_origin_x_m = -INITIAL_VIEW_RANGE_M
        self.map_origin_y_m = -INITIAL_VIEW_RANGE_M
        self.map_yaw_rad = 0.0
        self.display_origin_x_m = -INITIAL_VIEW_RANGE_M
        self.display_origin_y_m = -INITIAL_VIEW_RANGE_M
        self.map_dirty = False
        self.task_stats: dict[str, dict[str, int]] = {}
        self.trajectory_x_m: list[float] = []
        self.trajectory_y_m: list[float] = []
        self.trajectory_dirty = False
        self.path_x_m: list[float] = []
        self.path_y_m: list[float] = []
        self.path_dirty = False
        self.obstacle_x_m: list[float] = []
        self.obstacle_y_m: list[float] = []
        self.obstacle_dirty = False
        self.static_cloud_x_m: list[float] = []
        self.static_cloud_y_m: list[float] = []
        self.static_cloud_sequence = -1
        self.static_cloud_chunk_count = 0
        self.static_cloud_chunks: dict[int, tuple[int, list[float], list[float]]] = {}
        self.static_cloud_direction = 0
        self.static_cloud_dirty = False
        self.static_scan_mode = False
        self.static_view_direction: int | None = None
        self.free_heap_bytes = 0
        self.packet_count = 0
        self.rate_packet_count = 0
        self.rate_time = time.monotonic()
        self.draw_time = self.rate_time
        self.goal_sequence = 0

        toolbar = ttk.Frame(root, padding=10)
        toolbar.pack(fill=tk.X)
        ttk.Label(toolbar, text="串口").pack(side=tk.LEFT)
        self.selected_port = tk.StringVar()
        self.port_list = ttk.Combobox(toolbar, textvariable=self.selected_port, state="readonly", width=42)
        self.port_list.pack(side=tk.LEFT, padx=(8, 8))
        ttk.Button(toolbar, text="刷新", command=self.refresh_ports).pack(side=tk.LEFT, padx=(0, 8))
        self.connect_button = ttk.Button(toolbar, text="连接", command=self.connect)
        self.connect_button.pack(side=tk.LEFT, padx=(0, 8))
        self.disconnect_button = ttk.Button(toolbar, text="断开", command=self.disconnect, state=tk.DISABLED)
        self.disconnect_button.pack(side=tk.LEFT)
        ttk.Label(toolbar, text="右键地图设置目标").pack(side=tk.LEFT, padx=(12, 0))

        figure = Figure(figsize=(8, 7), dpi=100)
        self.axis = figure.add_subplot(111)
        self.axis.set_title("LD-D500 Occupancy Grid")
        self.axis.set_xlabel("X (m)")
        self.axis.set_ylabel("Y (m)")
        self.axis.set_aspect("equal", adjustable="box")
        self.axis.set_xlim(-INITIAL_VIEW_RANGE_M, INITIAL_VIEW_RANGE_M)
        self.axis.set_ylim(-INITIAL_VIEW_RANGE_M, INITIAL_VIEW_RANGE_M)
        self.axis.grid(True, linewidth=0.5, alpha=0.4)
        self.map_image = self.axis.imshow(
            self.map_values,
            origin="lower",
            interpolation="nearest",
            cmap="gray_r",
            vmin=0,
            vmax=100,
            extent=(-INITIAL_VIEW_RANGE_M, INITIAL_VIEW_RANGE_M,
                    -INITIAL_VIEW_RANGE_M, INITIAL_VIEW_RANGE_M),
        )
        self.vehicle_patch = Polygon(
            np.zeros((4, 2), dtype=float), closed=True,
            facecolor="tab:blue", edgecolor="red",
            linewidth=2.0, alpha=0.35, zorder=5,
        )
        self.axis.add_patch(self.vehicle_patch)
        self.heading_line, = self.axis.plot(
            [], [], color="red", linewidth=2.0, zorder=6,
        )
        self.goal_marker, = self.axis.plot(
            [], [], marker="x", markersize=10, markeredgewidth=2.0,
            color="lime", linestyle="None", zorder=7,
        )
        self.trajectory_line, = self.axis.plot(
            [], [], color="tab:orange", linewidth=1.5,
            marker=".", markersize=3.0, zorder=6,
        )
        self.path_line, = self.axis.plot(
            [], [], color="tab:cyan", linewidth=1.8, zorder=5,
        )
        self.obstacle_line, = self.axis.plot(
            [], [], color="tab:red", marker="o", markersize=7.0,
            linestyle="None", zorder=8, label="滤噪聚类障碍中心",
        )
        self.static_cloud_line, = self.axis.plot(
            [], [], color="0.35", marker=".", markersize=2.5,
            linestyle="None", zorder=4, label="50 mm 栅格累计点云",
        )
        self.canvas = FigureCanvasTkAgg(figure, master=root)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.mpl_connect("scroll_event", self.on_scroll)
        self.canvas.mpl_connect("button_press_event", self.on_button_press)

        self.status = tk.StringVar(value="未连接")
        ttk.Label(root, textvariable=self.status, padding=(10, 6)).pack(fill=tk.X)
        self.task_status = tk.StringVar(value="任务监控：等待数据")
        ttk.Label(root, textvariable=self.task_status, padding=(10, 2)).pack(fill=tk.X)
        self.refresh_ports()
        self.root.after(20, self.poll)

    def refresh_ports(self) -> None:
        previous = self.selected_port.get()
        ports = list(list_ports.comports())
        self.port_names = {f"{port.device}  {port.description}": port.device for port in ports}
        choices = list(self.port_names)
        self.port_list["values"] = choices
        self.selected_port.set(previous if previous in self.port_names else (choices[0] if choices else ""))
        if self.serial_port is None:
            self.connect_button.configure(state=tk.NORMAL if choices else tk.DISABLED)
            self.status.set("未连接" if choices else "未发现串口")

    def connect(self) -> None:
        port = self.port_names.get(self.selected_port.get())
        if port is None:
            return
        try:
            self.serial_port = serial.Serial(port, 230400, timeout=0)
        except (serial.SerialException, OSError) as exc:
            self.serial_port = None
            messagebox.showerror("串口连接失败", str(exc), parent=self.root)
            return

        self.rx_buffer.clear()
        self.map_values.fill(0)
        self.map_pending[:] = b"\x00" * MAP_BYTES
        self.map_sequence = -1
        self.map_chunk_count = 0
        self.map_chunks.clear()
        self.map_origin_x_m = -INITIAL_VIEW_RANGE_M
        self.map_origin_y_m = -INITIAL_VIEW_RANGE_M
        self.map_yaw_rad = 0.0
        self.map_pending_yaw_rad = 0.0
        self.task_stats.clear()
        self.trajectory_x_m.clear()
        self.trajectory_y_m.clear()
        self.trajectory_dirty = True
        self.path_x_m.clear()
        self.path_y_m.clear()
        self.path_dirty = True
        self.obstacle_x_m.clear()
        self.obstacle_y_m.clear()
        self.obstacle_dirty = True
        self.static_cloud_x_m.clear()
        self.static_cloud_y_m.clear()
        self.static_cloud_sequence = -1
        self.static_cloud_chunk_count = 0
        self.static_cloud_chunks.clear()
        self.static_cloud_direction = 0
        self.static_cloud_dirty = True
        self.static_scan_mode = False
        self.static_view_direction = None
        self.static_cloud_line.set_data([], [])
        self.map_image.set_visible(True)
        self.axis.set_title("LD-D500 Occupancy Grid")
        if self.axis.get_legend() is not None:
            self.axis.get_legend().remove()
        self.axis.set_xlim(-INITIAL_VIEW_RANGE_M, INITIAL_VIEW_RANGE_M)
        self.axis.set_ylim(-INITIAL_VIEW_RANGE_M, INITIAL_VIEW_RANGE_M)
        self.free_heap_bytes = 0
        self.display_origin_x_m = -INITIAL_VIEW_RANGE_M
        self.display_origin_y_m = -INITIAL_VIEW_RANGE_M
        self.map_dirty = True
        self.packet_count = 0
        self.rate_packet_count = 0
        self.rate_time = time.monotonic()
        self.draw_time = self.rate_time
        self.map_image.set_data(self.map_values)
        self.canvas.draw_idle()
        self.port_list.configure(state=tk.DISABLED)
        self.connect_button.configure(state=tk.DISABLED)
        self.disconnect_button.configure(state=tk.NORMAL)
        self.status.set(f"已连接 {port} | 地图包: 0 | 地图序号: - | 分片: 0/0")

    def disconnect(self) -> None:
        if self.serial_port is not None:
            self.serial_port.close()
            self.serial_port = None
        self.port_list.configure(state="readonly")
        self.disconnect_button.configure(state=tk.DISABLED)
        self.refresh_ports()

    def apply_map_packet(self, header: dict[str, int], payload: bytes) -> None:
        if header["chunk_count"] != MAP_CHUNK_COUNT:
            return
        if header["sequence"] != self.map_sequence:
            self.map_sequence = header["sequence"]
            self.map_chunk_count = header["chunk_count"]
            self.map_chunks.clear()
            self.map_pending[:] = b"\x00" * MAP_BYTES
            self.map_pending_origin_x_m = header["origin_x_mm"] / 1000.0
            self.map_pending_origin_y_m = header["origin_y_mm"] / 1000.0
            self.map_pending_yaw_rad = header["yaw_mrad"] / 1000.0

        chunk_index = header["chunk_index"]
        offset = chunk_index * USB_MAP_PAYLOAD_SIZE
        if offset >= MAP_BYTES or chunk_index >= self.map_chunk_count:
            return
        count = min(len(payload), MAP_BYTES - offset)
        self.map_pending[offset : offset + count] = payload[:count]
        self.map_chunks.add(chunk_index)
        if len(self.map_chunks) == self.map_chunk_count:
            self.map_values = np.frombuffer(self.map_pending, dtype=np.uint8).copy().reshape((MAP_SIZE, MAP_SIZE))
            self.map_origin_x_m = self.map_pending_origin_x_m
            self.map_origin_y_m = self.map_pending_origin_y_m
            self.map_yaw_rad = self.map_pending_yaw_rad
            self.map_dirty = True

    def apply_stats_packet(self, payload: bytes) -> None:
        if len(payload) < 10:
            return
        task_count = payload[0]
        expected_size = 10 + task_count * STATS_RECORD_SIZE
        if task_count > 8 or len(payload) < expected_size:
            return
        self.free_heap_bytes = int.from_bytes(payload[2:6], "little")
        stats: dict[str, dict[str, int]] = {}
        for index in range(task_count):
            offset = 10 + index * STATS_RECORD_SIZE
            name = payload[offset:offset + 16].split(b"\x00", 1)[0].decode(
                "ascii", errors="replace"
            )
            stats[name] = {
                "cpu_permille": int.from_bytes(payload[offset + 16:offset + 18], "little"),
                "runtime_ms": int.from_bytes(payload[offset + 18:offset + 22], "little"),
                "stack_words": int.from_bytes(payload[offset + 22:offset + 24], "little"),
            }
        self.task_stats = stats
        task_text = " | ".join(
            f"{name}:{item['cpu_permille'] / 10:.1f}%/{item['stack_words']}W"
            for name, item in stats.items()
        )
        self.task_status.set(
            f"任务监控 | 堆余量:{self.free_heap_bytes}B | {task_text}"
        )

    def apply_trajectory_packet(self, payload: bytes, path: bool = False) -> None:
        if len(payload) < 1:
            return
        count = payload[0]
        expected_size = 1 + count * TRAJECTORY_POINT_SIZE
        if count > 120 or len(payload) < expected_size:
            return
        x_m = [
            int.from_bytes(
                payload[1 + index * TRAJECTORY_POINT_SIZE:
                        5 + index * TRAJECTORY_POINT_SIZE],
                "little", signed=True,
            ) / 1000.0
            for index in range(count)
        ]
        y_m = [
            int.from_bytes(
                payload[5 + index * TRAJECTORY_POINT_SIZE:
                        9 + index * TRAJECTORY_POINT_SIZE],
                "little", signed=True,
            ) / 1000.0
            for index in range(count)
        ]
        if path:
            self.path_x_m, self.path_y_m = x_m, y_m
            self.path_dirty = True
        else:
            self.trajectory_x_m, self.trajectory_y_m = x_m, y_m
            self.trajectory_dirty = True

    def apply_obstacle_packet(self, payload: bytes) -> None:
        if len(payload) < 1:
            return
        count = payload[0]
        expected_size = 1 + count * OBSTACLE_POINT_SIZE
        if count > 16 or len(payload) < expected_size:
            return
        self.obstacle_x_m = [
            int.from_bytes(
                payload[1 + index * OBSTACLE_POINT_SIZE:
                        5 + index * OBSTACLE_POINT_SIZE],
                "little", signed=True,
            ) / 1000.0
            for index in range(count)
        ]
        self.obstacle_y_m = [
            int.from_bytes(
                payload[5 + index * OBSTACLE_POINT_SIZE:
                        9 + index * OBSTACLE_POINT_SIZE],
                "little", signed=True,
            ) / 1000.0
            for index in range(count)
        ]
        self.obstacle_dirty = True

    def apply_static_cloud_packet(self, header: dict[str, int], payload: bytes) -> None:
        if len(payload) < STATIC_CLOUD_HEADER_SIZE:
            return
        direction = payload[0]
        count = payload[1]
        chunk_index = header["chunk_index"]
        chunk_count = header["chunk_count"]
        if (direction >= len(STATIC_DIRECTIONS) or chunk_count < 1 or chunk_count > 16 or
                chunk_index >= chunk_count or count > STATIC_CLOUD_POINTS_PER_PACKET or
                len(payload) != STATIC_CLOUD_HEADER_SIZE + count * STATIC_CLOUD_POINT_SIZE):
            return

        sequence = header["sequence"]
        if sequence != self.static_cloud_sequence:
            self.static_cloud_sequence = sequence
            self.static_cloud_chunk_count = chunk_count
            self.static_cloud_chunks.clear()
        if chunk_count != self.static_cloud_chunk_count:
            return

        x_m = []
        y_m = []
        for index in range(count):
            offset = STATIC_CLOUD_HEADER_SIZE + index * STATIC_CLOUD_POINT_SIZE
            x_m.append(int.from_bytes(payload[offset:offset + 4], "little", signed=True) / 1000.0)
            y_m.append(int.from_bytes(payload[offset + 4:offset + 8], "little", signed=True) / 1000.0)
        self.static_cloud_chunks[chunk_index] = (direction, x_m, y_m)
        if len(self.static_cloud_chunks) != self.static_cloud_chunk_count:
            return

        chunks = [self.static_cloud_chunks[index] for index in range(self.static_cloud_chunk_count)]
        if any(chunk[0] != direction for chunk in chunks):
            self.static_cloud_chunks.clear()
            return
        self.static_cloud_direction = direction
        self.static_cloud_x_m = [point for _, xs, _ in chunks for point in xs]
        self.static_cloud_y_m = [point for _, _, ys in chunks for point in ys]
        self.static_cloud_dirty = True
        self.static_scan_mode = True

    def update_vehicle_marker(self) -> None:
        center_x = self.map_origin_x_m + INITIAL_VIEW_RANGE_M
        center_y = self.map_origin_y_m + INITIAL_VIEW_RANGE_M
        half_length = 0.128
        half_width = 0.128
        local_vertices = np.array(
            [
                [-half_length, -half_width],
                [-half_length, half_width],
                [half_length, half_width],
                [half_length, -half_width],
            ],
            dtype=float,
        )
        c = np.cos(self.map_yaw_rad)
        s = np.sin(self.map_yaw_rad)
        world_vertices = np.empty_like(local_vertices)
        world_vertices[:, 0] = center_x + c * local_vertices[:, 0] - s * local_vertices[:, 1]
        world_vertices[:, 1] = center_y + s * local_vertices[:, 0] + c * local_vertices[:, 1]
        self.vehicle_patch.set_xy(world_vertices)
        front_x = center_x - 0.22 * c
        front_y = center_y - 0.22 * s
        self.heading_line.set_data([center_x, front_x], [center_y, front_y])

    def poll(self) -> None:
        if self.serial_port is not None:
            try:
                now = time.monotonic()
                available = self.serial_port.in_waiting
                if available:
                    self.rx_buffer.extend(self.serial_port.read(available))
                    for header, payload in iter_map_packets(self.rx_buffer):
                        if header["type"] == 1:
                            self.apply_map_packet(header, payload)
                        elif header["type"] == 2:
                            self.apply_stats_packet(payload)
                        elif header["type"] == 3:
                            self.apply_trajectory_packet(payload)
                        elif header["type"] == 4:
                            self.apply_obstacle_packet(payload)
                        elif header["type"] == 5:
                            self.apply_trajectory_packet(payload, path=True)
                        elif header["type"] == 6:
                            self.apply_static_cloud_packet(header, payload)
                        self.packet_count += 1
                        self.rate_packet_count += 1

                if (self.map_dirty or self.trajectory_dirty or self.path_dirty or self.obstacle_dirty or self.static_cloud_dirty) and now - self.draw_time >= DRAW_INTERVAL_S:
                    shift_x = self.map_origin_x_m - self.display_origin_x_m
                    shift_y = self.map_origin_y_m - self.display_origin_y_m
                    xlim = self.axis.get_xlim()
                    ylim = self.axis.get_ylim()
                    if self.map_dirty:
                        self.map_image.set_data(self.map_values)
                        self.map_image.set_extent(
                            (
                                self.map_origin_x_m,
                                self.map_origin_x_m + MAP_SIZE * MAP_RESOLUTION_M,
                                self.map_origin_y_m,
                                self.map_origin_y_m + MAP_SIZE * MAP_RESOLUTION_M,
                            )
                        )
                        self.axis.set_xlim(xlim[0] + shift_x, xlim[1] + shift_x)
                        self.axis.set_ylim(ylim[0] + shift_y, ylim[1] + shift_y)
                        self.display_origin_x_m = self.map_origin_x_m
                        self.display_origin_y_m = self.map_origin_y_m
                    self.update_vehicle_marker()
                    self.trajectory_line.set_data(self.trajectory_x_m, self.trajectory_y_m)
                    self.path_line.set_data(self.path_x_m, self.path_y_m)
                    self.obstacle_line.set_data(self.obstacle_x_m, self.obstacle_y_m)
                    if self.static_scan_mode:
                        direction = self.static_cloud_direction
                        self.static_cloud_line.set_data(self.static_cloud_x_m, self.static_cloud_y_m)
                        if direction != self.static_view_direction:
                            self.axis.set_title(f"静态扫描点云与障碍拟合（{STATIC_DIRECTIONS[direction]}）")
                            self.map_image.set_visible(False)
                            self.goal_marker.set_visible(False)
                            self.trajectory_line.set_visible(False)
                            self.path_line.set_visible(False)
                            limits = ((-2.2, 0.0), (0.0, 2.2), (-2.2, 0.0), (0.0, 2.2))
                            xlim = (limits[0], limits[0], limits[1], limits[1])[direction]
                            ylim = (limits[1], limits[0], limits[1], limits[0])[direction]
                            self.axis.set_xlim(*xlim)
                            self.axis.set_ylim(*ylim)
                            self.axis.legend(handles=[self.static_cloud_line, self.obstacle_line],
                                             loc="upper right")
                            self.static_view_direction = direction
                    else:
                        self.static_cloud_line.set_data([], [])
                        self.map_image.set_visible(True)
                        self.goal_marker.set_visible(True)
                        self.trajectory_line.set_visible(True)
                        self.path_line.set_visible(True)
                        self.static_view_direction = None
                    self.canvas.draw_idle()
                    self.map_dirty = False
                    self.trajectory_dirty = False
                    self.path_dirty = False
                    self.obstacle_dirty = False
                    self.static_cloud_dirty = False
                    self.draw_time = now

                elapsed = now - self.rate_time
                if elapsed >= 1.0:
                    if self.static_scan_mode:
                        self.status.set(
                            f"已连接 {self.serial_port.port} | 静态区域:{STATIC_DIRECTIONS[self.static_cloud_direction]} | "
                            f"累计点云:{len(self.static_cloud_x_m)} | 拟合障碍:{len(self.obstacle_x_m)} | "
                            f"包/秒: {self.rate_packet_count / elapsed:.0f}"
                        )
                    else:
                        self.status.set(
                            f"已连接 {self.serial_port.port} | 地图包: {self.packet_count} | "
                            f"包/秒: {self.rate_packet_count / elapsed:.0f} | "
                            f"地图序号: {self.map_sequence} | "
                            f"分片: {len(self.map_chunks)}/{self.map_chunk_count} | "
                            f"占用格: {int(np.count_nonzero(self.map_values >= 80))}"
                        )
                    self.rate_packet_count = 0
                    self.rate_time = now
            except (serial.SerialException, OSError) as exc:
                self.disconnect()
                self.status.set(f"串口已断开: {exc}")
        self.root.after(20, self.poll)

    def send_goal(self, goal_x_m: float, goal_y_m: float) -> None:
        if self.serial_port is None:
            self.status.set("请先连接串口")
            return
        self.goal_sequence = (self.goal_sequence + 1) & 0xFFFFFFFF
        packet = bytearray(b"\xA5\x5A")
        packet.extend(bytes((GOAL_COMMAND_TYPE, GOAL_COMMAND_VERSION)))
        packet.extend(self.goal_sequence.to_bytes(4, "little"))
        packet.extend(int(round(goal_x_m * 1000.0)).to_bytes(4, "little", signed=True))
        packet.extend(int(round(goal_y_m * 1000.0)).to_bytes(4, "little", signed=True))
        packet.append(crc8(packet))
        try:
            self.serial_port.write(packet)
        except (serial.SerialException, OSError) as exc:
            self.disconnect()
            self.status.set(f"串口已断开: {exc}")
            return
        self.goal_marker.set_data([goal_x_m], [goal_y_m])
        self.canvas.draw_idle()
        self.status.set(f"目标已发送 ({goal_x_m:.3f}, {goal_y_m:.3f}) m")

    def on_button_press(self, event) -> None:
        if self.static_scan_mode or event.inaxes is not self.axis or event.button not in (3, "right"):
            return
        if event.xdata is None or event.ydata is None:
            return
        self.send_goal(float(event.xdata), float(event.ydata))

    def on_scroll(self, event) -> None:
        if event.inaxes is None or event.xdata is None or event.ydata is None:
            return
        zoom_factor = 0.8 if event.button == "up" else 1.25
        xlim = event.inaxes.get_xlim()
        ylim = event.inaxes.get_ylim()
        map_span = MAP_SIZE * MAP_RESOLUTION_M
        half_width = min((xlim[1] - xlim[0]) * zoom_factor, map_span) / 2
        half_height = min((ylim[1] - ylim[0]) * zoom_factor, map_span) / 2
        center_x = event.xdata + ((xlim[0] + xlim[1]) / 2 - event.xdata) * zoom_factor
        center_y = event.ydata + ((ylim[0] + ylim[1]) / 2 - event.ydata) * zoom_factor
        center_x = max(self.map_origin_x_m + half_width,
                       min(center_x, self.map_origin_x_m + map_span - half_width))
        center_y = max(self.map_origin_y_m + half_height,
                       min(center_y, self.map_origin_y_m + map_span - half_height))
        event.inaxes.set_xlim(
            center_x - half_width,
            center_x + half_width,
        )
        event.inaxes.set_ylim(
            center_y - half_height,
            center_y + half_height,
        )
        self.canvas.draw_idle()

    def close(self) -> None:
        if self.serial_port is not None:
            self.serial_port.close()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    LidarViewer(root)
    root.mainloop()


if __name__ == "__main__":
    main()
