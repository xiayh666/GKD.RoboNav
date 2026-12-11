#!/usr/bin/env python3
"""Observe terrain RViz topics without recording raw sensor data or moving hardware."""
import argparse
import json
import math
import struct
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray, Marker


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=12.)
    parser.add_argument('--out', default='doc/terrain-map/results/rviz/live.json')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('terrain_map_output_probe')
    result = dict(voxel_messages=0, nonempty_voxel_messages=0, marker_messages=0,
                  populated_marker_messages=0, max_voxels=0, max_cells=0,
                  blocked_cells_seen=0, unknown_cells_seen=0, traversable_cells_seen=0)
    diagnostics = []

    def cloud(m):
        assert m.header.frame_id == 'odom'
        result['voxel_messages'] += 1
        count = m.width*m.height
        result['max_voxels'] = max(result['max_voxels'], count)
        assert count <= 40000
        if count:
            result['nonempty_voxel_messages'] += 1
            offsets = {f.name: f.offset for f in m.fields}
            for i in range(min(count, 1000)):
                for axis in ('x', 'y', 'z'):
                    value, = struct.unpack_from('>f' if m.is_bigendian else '<f', m.data,
                                                i*m.point_step+offsets[axis])
                    assert math.isfinite(value)
            result['last_voxel_stamp_ns'] = m.header.stamp.sec*1000000000+m.header.stamp.nanosec

    def markers(m):
        result['marker_messages'] += 1
        for item in m.markers:
            assert item.header.frame_id == 'odom'
            if item.ns == 'terrain_status':
                result['last_legend'] = item.text
            if item.ns == 'terrain_cells' and item.points:
                assert item.type == Marker.CUBE_LIST and len(item.colors) == len(item.points)
                assert len(item.points) <= 2500
                result['populated_marker_messages'] += 1
                result['max_cells'] = max(result['max_cells'], len(item.points))
                for p, c in zip(item.points, item.colors):
                    assert all(math.isfinite(v) for v in (p.x, p.y, p.z))
                    key = 'blocked_cells_seen' if c.r > .9 and c.g < .3 else (
                        'traversable_cells_seen' if c.g > .8 and c.r < .3 else 'unknown_cells_seen')
                    result[key] += 1

    def diagnostic(m):
        for status in m.status:
            if status.name == 'terrain_map/analysis':
                diagnostics.append(dict(message=status.message, **{v.key: v.value for v in status.values}))

    node.create_subscription(PointCloud2, '/terrain_map/voxels', cloud, 2)
    node.create_subscription(MarkerArray, '/terrain_map/markers', markers, 5)
    node.create_subscription(DiagnosticArray, '/point_lio/diagnostics', diagnostic, 10)
    begin = time.monotonic()
    try:
        while time.monotonic()-begin < args.seconds:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result['observed_s'] = time.monotonic()-begin
    result['diagnostics'] = diagnostics
    result['finite_and_bounded'] = True
    output = Path(args.out)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    assert result['nonempty_voxel_messages'] >= 2, 'no sustained terrain voxel output'
    assert result['populated_marker_messages'] >= 2, 'no sustained terrain assessment output'


if __name__ == '__main__':
    main()
