#!/usr/bin/env python3
"""Publish the factory occupancy grid with transient-local durability."""

from __future__ import annotations

from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import MapMetaData, OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def _read_pgm(path: Path) -> tuple[int, int, int, bytes]:
    data = path.read_bytes()
    index = 0

    def token() -> str:
        nonlocal index
        while index < len(data) and chr(data[index]).isspace():
            index += 1
        if index < len(data) and data[index] == ord("#"):
            while index < len(data) and data[index] not in (10, 13):
                index += 1
            return token()
        start = index
        while index < len(data) and not chr(data[index]).isspace():
            index += 1
        return data[start:index].decode("ascii")

    magic = token()
    if magic != "P5":
        raise ValueError(f"Only binary PGM P5 maps are supported, got {magic!r}.")
    width = int(token())
    height = int(token())
    max_value = int(token())
    while index < len(data) and chr(data[index]).isspace():
        index += 1
    return width, height, max_value, data[index:]


def _occupancy_from_pixel(pixel: int, occupied_thresh: float, free_thresh: float, negate: int) -> int:
    value = pixel / 255.0
    if negate:
        value = 1.0 - value
    occupied = 1.0 - value
    if occupied > occupied_thresh:
        return 100
    if occupied < free_thresh:
        return 0
    return -1


def load_map(map_yaml: Path) -> OccupancyGrid:
    config = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    image_path = (map_yaml.parent / config["image"]).resolve()
    width, height, max_value, raster = _read_pgm(image_path)
    if max_value != 255:
        raise ValueError(f"Expected max PGM value 255, got {max_value}.")
    if len(raster) != width * height:
        raise ValueError(f"PGM raster size mismatch: {len(raster)} != {width * height}.")

    resolution = float(config["resolution"])
    origin_values = [float(value) for value in config["origin"]]
    occupied_thresh = float(config.get("occupied_thresh", 0.65))
    free_thresh = float(config.get("free_thresh", 0.25))
    negate = int(config.get("negate", 0))

    msg = OccupancyGrid()
    msg.header.frame_id = "map"
    msg.info = MapMetaData()
    msg.info.resolution = resolution
    msg.info.width = width
    msg.info.height = height
    msg.info.origin.position.x = origin_values[0]
    msg.info.origin.position.y = origin_values[1]
    msg.info.origin.position.z = 0.0
    msg.info.origin.orientation.w = 1.0

    # OccupancyGrid starts at the map origin, while PGM stores rows top-to-bottom.
    cells: list[int] = []
    for row_from_bottom in range(height):
        pgm_row = height - 1 - row_from_bottom
        row_start = pgm_row * width
        for col in range(width):
            cells.append(_occupancy_from_pixel(raster[row_start + col], occupied_thresh, free_thresh, negate))
    msg.data = cells
    return msg


class StaticMapPublisher(Node):
    def __init__(self) -> None:
        super().__init__("factory_static_map_publisher")
        self.declare_parameter("map_yaml", "/tmp/c15_factory_rescue_nav_map/factory_map.yaml")
        map_yaml = Path(self.get_parameter("map_yaml").get_parameter_value().string_value)
        self.map_msg = load_map(map_yaml)
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.publisher = self.create_publisher(OccupancyGrid, "/map", qos)
        self.timer = self.create_timer(1.0, self.publish_map)
        self.publish_map()
        self.get_logger().info(f"Publishing static factory map: {map_yaml}")

    def publish_map(self) -> None:
        self.map_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.map_msg)


def main() -> None:
    rclpy.init()
    node = StaticMapPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
