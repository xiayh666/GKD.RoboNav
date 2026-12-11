#!/usr/bin/env python3
"""Interactive real Arena/Webots LiDAR lab; drag solids in the Webots GUI.

Runs a separate runtime, no motor program, no missions, no formal project edits.
"""
import argparse
import json
import os
import re
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = '''<!doctype html><meta charset="utf-8"><title>地图清除实机链路验收</title>
<style>body{font:16px sans-serif;background:#eee;margin:24px}canvas{background:white;border:1px solid #888}pre{white-space:pre-wrap}button{padding:8px;margin:8px}</style>
<h2>Arena / Webots 地图清除验收</h2>
<p>在 Webots 选中橙色 move-box，Shift＋鼠标左键拖动。蓝色 occluder 用于遮挡实验。不要移动雷达机器人。</p>
<p>黑色为实际输出的二维命中，不是自由空间分类。网格外和白色区域不保证可通行。旧地图停更时会撤销。</p>
<p>本窗口不驱动机器人、不发导航任务。灰色为当前图层不负责的区域；白色仅表示无命中。保留时间见下方 map_window。</p>
<label>图层 <select id="layer"><option value="grid">合成地图</option><option value="local_grid">局部地图</option><option value="global_grid">全局地图</option></select></label>
<button onclick="paused=!paused">暂停／继续本窗口刷新（物理仍运行）</button><span id="status">连接中</span><br>
<canvas width="700" height="700" id="map"></canvas><pre id="info"></pre>
<script>
let paused=false,busy=false,lastFrame=null;const canvas=document.getElementById('map'),ctx=canvas.getContext('2d');
async function update(){if(paused||busy)return;busy=true;try{
 const response=await fetch('/snapshot',{cache:'no-store'});if(!response.ok)throw Error(await response.text());
 const value=await response.json(), s=value.snapshot||{},g=s[document.getElementById('layer').value];
 const frame=JSON.stringify([s.state,s.source_epoch,s.resets,s.sequence,s.time_ns,document.getElementById('layer').value]);
 if(frame===lastFrame)return;lastFrame=frame;
 ctx.clearRect(0,0,700,700);document.getElementById('status').textContent=s.state||'等待';
 if(g&&s.state==='tracking'){
 const sx=700/g.width,sy=700/g.height;
 const buffer=document.createElement('canvas');buffer.width=g.width;buffer.height=g.height;
 const raster=buffer.getContext('2d'),pixels=raster.createImageData(g.width,g.height);
 for(let y=0;y<g.height;y++)for(let x=0;x<g.width;x++){const v=g.data[y*g.width+x],i=((g.height-1-y)*g.width+x)*4;const color=v===100?34:v===-1?210:255;pixels.data[i]=pixels.data[i+1]=pixels.data[i+2]=color;pixels.data[i+3]=255;}
 raster.putImageData(pixels,0,0);ctx.imageSmoothingEnabled=false;ctx.drawImage(buffer,0,0,700,700);
 const w=s.map_window;if(w){ctx.strokeStyle='#1266dd';ctx.setLineDash([5,5]);ctx.beginPath();ctx.ellipse((w.center_xy[0]-g.origin[0])/g.resolution*sx,700-(w.center_xy[1]-g.origin[1])/g.resolution*sy,w.radius_m/g.resolution*sx,w.radius_m/g.resolution*sy,0,0,Math.PI*2);ctx.stroke();ctx.setLineDash([]);}
 const p=s.position_m;if(p){ctx.fillStyle='#1266dd';ctx.beginPath();ctx.arc((p[0]-g.origin[0])/g.resolution*sx,700-(p[1]-g.origin[1])/g.resolution*sy,6,0,7);ctx.fill();}
 }
 document.getElementById('info').textContent=JSON.stringify({state:s.state,sequence:s.sequence,time_ns:s.time_ns,resets:s.resets,source_epoch:s.source_epoch,input_skipped_scans:s.input_skipped_scans,imu_bridged_gaps:s.imu_bridged_gaps,position_m:s.position_m,matched_points:s.matched_points,hit_cells:g?g.data.filter(x=>x===100).length:null,error:s.error,clearing:s.clearing,map_window:s.map_window,layer:document.getElementById('layer').value},null,2);
 }catch(e){ctx.clearRect(0,0,700,700);document.getElementById('status').textContent='连接失效：'+e;}finally{busy=false;}}
document.getElementById('layer').addEventListener('change',()=>{lastFrame=null;update();});
setInterval(update,100);update();
</script>'''


def request(origin, path, body=None):
    req = urllib.request.Request(origin+'/api/v1/'+path,
        data=None if body is None else json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=4) as response:
        return json.load(response)


def wait(function, seconds):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        value = function()
        if value:
            return value
        time.sleep(.2)
    raise TimeoutError('Arena operation timed out')


def read_native_output(path):
    # Only an explicitly supplied native output file; no private state discovery.
    with path.open('rb') as stream:
        stat = os.fstat(stream.fileno())
        if stat.st_size > 4*1024*1024 or time.time()-stat.st_mtime > 2:
            return {'available': False, 'snapshot': {'state': 'input_stale'}}
        raw = stream.read(4*1024*1024+1)
    if len(raw) > 4*1024*1024:
        raise ValueError('navigation output exceeds 4MB')
    snapshot = json.loads(raw)
    if snapshot.get('schema_version') != 1:
        raise ValueError('unsupported native navigation schema')
    return {'available': True, 'snapshot': snapshot}


def start_viewer(port, get_snapshot):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            try:
                if self.path == '/':
                    content, mime = PAGE.encode(), 'text/html; charset=utf-8'
                elif self.path == '/snapshot':
                    value = get_snapshot()
                    snapshot = value.get('snapshot')
                    if snapshot:
                        snapshot = {k: snapshot.get(k) for k in ('state', 'sequence', 'time_ns', 'generation', 'resets', 'source_epoch', 'input_skipped_scans', 'imu_bridged_gaps', 'position_m', 'matched_points', 'map_points', 'grid', 'local_grid', 'global_grid', 'map_window', 'clearing', 'error')}
                    content, mime = json.dumps({'available': value.get('available'), 'snapshot': snapshot}, separators=(',', ':')).encode(), 'application/json'
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', mime)
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(content)
            except (OSError, ValueError) as error:
                self.send_error(503, str(error))
        def log_message(self, *_):
            pass
    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arena', type=Path, default=Path('/home/xiayh/gkd/gkd_arena/.worktrees/main'))
    parser.add_argument('--catalog', default='http://127.0.0.1:17900')
    parser.add_argument('--port', type=int, default=17904)
    parser.add_argument('--view-port', type=int, default=17905)
    parser.add_argument('--with-control', action='store_true', help='Start existing RoboCtrl and navigation execution inside the simulated robot')
    parser.add_argument('--sim-control-binary', type=Path, help='Override the simulated RoboCtrl binary (Arena only)')
    parser.add_argument('--headless', action='store_true', help='Only for startup verification; no interactive dragging')
    parser.add_argument('--seconds', type=float, help='Stop automatically after this many seconds; default wait for Ctrl-C')
    parser.add_argument('--prepare-only', action='store_true')
    parser.add_argument('--view-output', type=Path, help='View this explicit native navigation.json only; do not start or stop any scene')
    args = parser.parse_args()
    if args.view_output is not None:
        stopped = threading.Event()
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: stopped.set())
        server = start_viewer(args.view_port, lambda: read_native_output(args.view_output))
        print(f'Native map viewer: http://127.0.0.1:{args.view_port}', flush=True)
        started = time.monotonic()
        try:
            while not stopped.wait(.2):
                if args.seconds is not None and time.monotonic()-started >= args.seconds:
                    break
        finally:
            server.shutdown()
            server.server_close()
        return
    workspace = Path(__file__).resolve().parents[1]
    arena = args.arena.resolve()
    for port in (args.port, args.view_port):
        with socket.socket() as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(('127.0.0.1', port))
    root = Path(tempfile.mkdtemp(prefix='arena-clearing-lab-'))
    print('Lab directory:', root, flush=True)
    variants = request(args.catalog, 'definitions/infantry%3A1.0.3/variants')
    variant = next(v for v in variants if v['id'] == 'sentry')
    robot = json.loads((arena/'configs/robots/infantry.json').read_text())
    for mount in robot.get('read_only_mounts', []):
        mount['source'] = str((arena/'configs/robots'/mount['source']).resolve())
    source_proto = arena/'assets/robots/infantry/model'/variant['prototype']
    # Experimental profile only: remove minRange/near ambiguity in +inf.
    prototype = source_proto.read_text().replace('near 0.01 minRange 0.1 ', 'near 0.01 minRange 0.01 ')
    prototype = re.sub(r'"(\.\.?/[^"\n]+)"', lambda m: json.dumps(str((source_proto.parent/m[1]).resolve())), prototype)
    lab_proto = root/source_proto.name
    lab_proto.write_text(prototype)
    robot['model']['prototype'] = str(lab_proto)
    native = json.loads((workspace/'configs/sentry.json').read_text())
    native.update(accumulate_observations=False, integrate_observation_rays=False,
                  min_voxel_points=1, min_frames=1, local_map_radius=None)
    (root/'native.json').write_text(json.dumps(native))
    control_programs = robot['programs']
    robot['programs'] = [{'id': 'navigation', 'purpose': 'navigation', 'execution': {'kind': 'native'},
        'files': [{'source': str(workspace), 'target': '/opt/robot/GKD.RoboNav'},
                  {'source': str(root/'native.json'), 'target': '/opt/robot/clearing.json'}],
        'command': ['/usr/bin/python3', '/opt/robot/GKD.RoboNav/tools/arena_source.py',
                    '--lidar', 'mid360', '--binary', '/opt/robot/GKD.RoboNav/target/release/robonav',
                    '--config', '/opt/robot/clearing.json', '--local-controller', 'mppi'],
        'interfaces': ['navigation_data'], 'depends_on': [],
        'ready_file': '/work/navigation-ready', 'startup_timeout_ms': 60000}]
    robot['interfaces'] = variant['spec']['interfaces']
    robot['interfaces']['programs'] = {'navigation': ['navigation_data']}
    if args.with_control:
        # Use the shipped native profile and robot-local interfaces unchanged.
        for mount in robot['read_only_mounts']:
            if mount['target'] == '/opt/robot/native/roboctrl' and args.sim_control_binary is not None:
                mount['source'] = str(args.sim_control_binary.resolve(strict=True))
            if mount['target'] == '/opt/robot/native/config.json':
                mount['source'] = str(arena/'configs/native/infantry-navigation.json')
        link = {'control_port': 11451, 'navigation_port': 11456,
                'feedback_bus': 'can0', 'yaw_feedback_id': 0x205,
                'encoder_counts': 8192, 'yaw_zero_rad': 0., 'motor_ratio': 1.}
        (root/'navigation-link.json').write_text(json.dumps(link))
        nav = robot['programs'][0]
        nav['files'].append({'source': str(root/'navigation-link.json'), 'target': '/opt/robot/navigation-link.json'})
        nav['command'] += ['--control-config', '/opt/robot/navigation-link.json']
        nav['interfaces'] = ['navigation_data', 'can0', 'navigation_command']
        nav['depends_on'] = ['roboctrl']
        robot['programs'] = control_programs + [nav]
        robot['interfaces']['programs'] = {
            'observer': ['can0'],
            'roboctrl': ['can0', 'can1', 'serial1', 'referee', 'native_navigation_control'],
            'navigation': nav['interfaces'],
        }
    lidar = variant['spec']['entries']['component:mid360']['lidar']
    robot['hardware']['lidars'] = [{'name': 'mid360', 'device': 'arena_lidar_mid360',
        'horizontal_resolution': lidar['horizontal_resolution'], 'vertical_resolution': lidar['vertical_resolution'],
        'max_range_m': lidar['max_range_m'], 'interface': 'navigation_data', 'address': '127.0.0.1', 'port': 19090}]
    objects = [
        {'id': 'move-box', 'geometry': {'kind': 'box', 'size_m': [.6, .6, 1.]},
         'translation_m': [0., -2., .55], 'yaw_rad': 0., 'color': '#ef8c20', 'mass_kg': None},
        {'id': 'occluder', 'geometry': {'kind': 'box', 'size_m': [.2, 1.4, 1.4]},
         'translation_m': [-.8, .5, .75], 'yaw_rad': 0., 'color': '#3588cc', 'mass_kg': None},
    ]
    documents = {'robot.json': robot, 'scene.json': {'config_version': 1, 'id': 'clearing-lab',
        'world': str(arena/'assets/simulation/infantry/1.0.2/worlds/ordinary.wbt'),
        'robots': [{'id': 'sentry', 'definition': 'robot.json', 'translation_m': [-2., -2., .02], 'yaw_rad': 0}],
        'objects': objects},
        'platform.json': {'config_version': 1, 'manager_bind': f'127.0.0.1:{args.port}', 'scene': 'scene.json',
            'webots': {'executable': '/usr/bin/webots', 'controller': str(arena/'target/debug/arena-webots'),
                       'headless': args.headless, 'startup_timeout_ms': 120000}}}
    for name, document in documents.items():
        (root/name).write_text(json.dumps(document, indent=2))
    if args.prepare_only:
        return
    origin = f'http://127.0.0.1:{args.port}'
    stopped = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())
    server = start_viewer(args.view_port, lambda: request(origin, 'robots/sentry/navigation'))
    log = (root/'runtime.log').open('w')
    process = subprocess.Popen([str(arena/'target/debug/arena-runtime'), '--config', str(root/'platform.json'),
        '--state-directory', str(root/'state')], stdout=log, stderr=subprocess.STDOUT)
    def online():
        try:
            return request(origin, 'health')
        except OSError:
            return None
    def operation(path):
        op = request(origin, path, {})
        value = wait(lambda: (r if (r := request(origin, 'operations/'+op['id']))['state'] in ('completed', 'failed') else None), 180)
        if value['state'] != 'completed':
            raise RuntimeError(value)
    try:
        wait(online, 15)
        operation('scene/start')
        print(f'Live map: http://127.0.0.1:{args.view_port} / drag move-box in Webots. Ctrl-C stops this lab.', flush=True)
        started = time.monotonic()
        while not stopped.wait(.5):
            if process.poll() is not None:
                raise RuntimeError('Arena runtime exited; see '+str(root/'runtime.log'))
            if args.seconds is not None and time.monotonic()-started >= args.seconds:
                break
    finally:
        try:
            operation('scene/stop')
        except (OSError, ValueError, RuntimeError, TimeoutError) as error:
            print('Stop:', error, flush=True)
        process.terminate()
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        server.shutdown()
        server.server_close()
        log.close()


if __name__ == '__main__':
    main()
