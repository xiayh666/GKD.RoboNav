#!/usr/bin/env python3
"""Arena robot-local sensor transport for the native RoboNav executable. No ROS."""
import argparse
import json
import os
from pathlib import Path
import select
import subprocess
import time
import urllib.request

MAX_BYTES = 4 * 1024 * 1024
NATIVE_MAX_BYTES = 16 * 1024 * 1024


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lidar')
    parser.add_argument('--binary', required=True)
    parser.add_argument('--config', required=True)
    parser.add_argument('--control-config', type=Path)
    parser.add_argument('--output', type=Path, default=Path('/work/navigation.json'))
    parser.add_argument('--ready-file', type=Path, default=Path('/work/navigation-ready'))
    parser.add_argument('--denoise-capture', type=Path)
    parser.add_argument('--no-denoise', action='store_true')
    parser.add_argument('--local-controller', choices=['mppi'], default='mppi')
    parser.add_argument('--denoiser-model', type=Path, default=Path(__file__).resolve().parents[1] / 'models/region-denoiser-v2.pt')
    args = parser.parse_args()
    from denoise_dispatch import DenoiseDispatch
    from route_dispatch import RouteDispatch
    native_config = json.loads(Path(args.config).read_text())
    planner = RouteDispatch(args.output.with_name('route-mission.json'), controller=args.local_controller,
                            mount_rotation=native_config.get('mount_rotation', [0., 0., 0.]))
    control = None
    if args.control_config:
        os.environ.setdefault('OPENBLAS_NUM_THREADS', '2')
        os.environ.setdefault('OMP_NUM_THREADS', '2')
        from navigation_link import NavigationLink
        native_config = json.loads(Path(args.config).read_text())
        control = NavigationLink(json.loads(args.control_config.read_text()), native_config.get('mount_rotation', [0., 0., 0.]))
    denoiser = None if args.no_denoise else DenoiseDispatch(args.denoiser_model, args.denoise_capture)
    sensors = json.loads(os.environ.get('ARENA_LIDARS', '{}'))
    if args.lidar:
        sensor = sensors[args.lidar]
    elif len(sensors) == 1:
        sensor = next(iter(sensors.values()))
    else:
        parser.error('bind exactly one LiDAR interface, or select --lidar')
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    process = None
    process_epoch = time.monotonic_ns() // 1000
    last = None
    received = time.monotonic()

    from pointcloud_mask import exclude_near_returns, filter_density
    def save(result):
        mission = planner.mission()
        ignore_radius = float((mission or {}).get('config', {}).get('pointcloud_ignore_radius', 0.))
        density_radius = float((mission or {}).get('config', {}).get('pointcloud_density_radius', .15))
        min_neighbors = (mission or {}).get('config', {}).get('pointcloud_min_neighbors', 0)
        mount_translation = native_config.get('mount_translation', [0.,0.,0.])
        mount_rotation = native_config.get('mount_rotation', [0.,0.,0.])
        if denoiser is not None:
            config = {'ignore_radius': ignore_radius, 'density_radius': density_radius,
                      'min_neighbors': min_neighbors, 'mount_translation': mount_translation,
                      'mount_rotation': mount_rotation}
            # Inference and postfilters share the bounded worker; no KDTree on ingestion.
            denoiser.submit(dict(result, _postfilter=config))
            filtered = denoiser.view(result)
            if filtered.get('state') == 'ready' and filtered.get('_postfilter') != config:
                filtered = {'state':'pending','reason':'waiting_for_postfilter_config','result':None}
            result['denoise'] = {k:v for k,v in filtered.items() if k != '_postfilter'}
        # Current raw hits remain a conservative veto until neural results arrive.
        result = exclude_near_returns(result, ignore_radius, mount_translation, mount_rotation)
        if denoiser is None:
            result = filter_density(result, density_radius, min_neighbors)
        result['planning'] = planner.update(result)
        if control is not None:
            result['planning']['control_link'] = control.update(result, result['planning'], navigation_mode=mission is not None)
        result.pop('denoise_evidence', None)
        result['received_wall_ns'] = time.time_ns()
        temporary = args.output.with_suffix('.tmp')
        temporary.write_text(json.dumps(result, separators=(',', ':')))
        temporary.replace(args.output)

    def stop():
        nonlocal process
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            process = None

    args.ready_file.unlink(missing_ok=True)
    save({'schema_version': 1, 'state': 'initializing', 'grid': None})
    try:
        while True:
            started = time.monotonic()
            try:
                with opener.open(sensor['scan_url'], timeout=.3) as response:
                    data = response.read(MAX_BYTES + 1)
                if len(data) > MAX_BYTES:
                    raise ValueError('sensor packet exceeds 4MB')
                packet = json.loads(data)
                if packet.get('generation') != sensor['generation']:
                    raise ValueError('sensor generation mismatch')
                identity = (packet['sequence'], packet['end_ns'])
                if identity != last:
                    if process is None:
                        process_epoch += 1
                        process = subprocess.Popen([args.binary, '--config', args.config],
                                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                                   env=dict(os.environ, **({'ROBONAV_DENOISE_EVIDENCE': '1'} if denoiser else {})))
                    process.stdin.write(data.rstrip(b'\n') + b'\n')
                    process.stdin.flush()
                    if not select.select([process.stdout], [], [], 2)[0]:
                        raise TimeoutError('native pipeline output timeout')
                    line = process.stdout.readline(NATIVE_MAX_BYTES + 1)
                    if not line or len(line) > NATIVE_MAX_BYTES or not line.endswith(b'\n'):
                        raise ValueError('invalid native output')
                    result = json.loads(line)
                    result['source_epoch'] = process_epoch
                    save(result)
                    if result['state'] == 'tracking' and result.get('grid'):
                        args.ready_file.touch()
                    last, received = identity, time.monotonic()
                elif time.monotonic() - received > 1:
                    raise TimeoutError('sensor source stopped advancing')
            except (OSError, ValueError, KeyError, TypeError) as error:
                # Withdraw stale output. Never refresh an old map's receive time.
                if time.monotonic() - received > 1:
                    save({'schema_version': 1, 'state': 'input_stale', 'grid': None,
                          'error': str(error)})
                    stop()
                    last = None
            time.sleep(max(0, .02 - (time.monotonic() - started)))
    finally:
        stop()
        if denoiser is not None:
            denoiser.close()
        planner.close()
        if control is not None:
            control.close()


if __name__ == '__main__':
    main()
