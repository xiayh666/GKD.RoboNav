"""Bounded, process-isolated local planner JSON-lines worker."""
import json
import sys
import argparse
from collections import deque
import numpy as np
from route_mppi import Config, Planner


def main():
    arguments = argparse.ArgumentParser()
    arguments.add_argument('--controller', choices=['mppi'], default='mppi')
    arguments.add_argument('--mount-rotation', type=float, nargs=3, default=[0., 0., 0.])
    args = arguments.parse_args()
    factory = Planner
    planner = None
    current = None
    previous_time = None
    frame_periods = deque(maxlen=10)
    while True:
        line = sys.stdin.buffer.readline(4*1024*1024+1)
        if not line:
            return
        if len(line) > 4*1024*1024 or not line.endswith(b'\n'):
            raise ValueError('planner request capacity')
        request = json.loads(line)
        mission = request['mission']
        config = Config(**mission.get('config', {}))
        if mission['id'] != current:
            planner = factory(config)
            current = mission['id']
            previous_time = None
            frame_periods.clear()
        elif planner.config != config:
            planner = planner.reconfigure(config)
        frame = request['frame']
        if previous_time is not None:
            period = (frame['time_ns']-previous_time)*1e-9
            if 0 < period <= .5:
                frame_periods.append(period)
        previous_time = frame['time_ns']
        # Latest-slot planning observed at the next source publication is about
        # two source periods old. Estimate in simulation time, without extending
        # command expiry or changing the physical footprint.
        frame.setdefault('prediction_delay_s', min(.3, 2*float(np.median(frame_periods))) if frame_periods else 0.)
        result = planner.plan(frame, mission)
        print(json.dumps(result, separators=(',', ':'), allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
