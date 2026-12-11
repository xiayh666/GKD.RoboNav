#!/usr/bin/env python3
"""Interactive route/MPPI preview for the independent lab; no actuator access."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from arena_clearing_lab import PAGE, request, read_native_output

ORIGIN = 'http://127.0.0.1:17904'
NATIVE_OUTPUT = None
PAGE = PAGE.replace('<h2>Arena / Webots 地图清除验收</h2>', '<h2>路线＋MPPI 规划验收（机器人不行驶）</h2><p>点击地图设置目标；红线为航点路线，绿色为预测轨迹。拖动Webots箱子检查绕障。</p><button id="stop">停止规划</button><span id="mission"></span>')
PAGE = PAGE.replace('let paused=false', 'let latest=null;let paused=false')
PAGE = PAGE.replace("const frame=JSON.stringify", "latest=value;window.routeSnapshot=value;const frame=JSON.stringify")
PAGE = PAGE.replace(' const w=s.map_window;', ''' for(const [points,color] of [[s.planning?.route,'#c33'],[s.planning?.trajectory,'#19833b']]){
 if(points?.length){ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();points.forEach((p,i)=>{const x=(p[0]-g.origin[0])/g.resolution*sx,y=700-(p[1]-g.origin[1])/g.resolution*sy;i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();}}
 const w=s.map_window;''')
PAGE = PAGE.replace('layer:document.getElementById', 'planning:s.planning,layer:document.getElementById')
PAGE = PAGE.replace('setInterval(update,100);update();', '''async function mission(goal){try{
 const s=latest?.snapshot;if(!s||s.state!=='tracking')throw Error('定位尚未就绪');
 const body={runtime_generation:latest.runtime_generation,generation:s.generation,source_epoch:s.source_epoch,resets:s.resets,enabled:!!goal,route:goal?[s.position_m.slice(0,2),goal]:[]};
 const r=await fetch('/mission',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});if(!r.ok)throw Error(await r.text());document.getElementById('mission').textContent=goal?'规划中（无底盘执行）':'已停止';
 }catch(e){document.getElementById('mission').textContent=String(e);}}
 canvas.addEventListener('click',e=>{const g=latest?.snapshot?.[document.getElementById('layer').value];if(!g)return;const r=canvas.getBoundingClientRect();mission([g.origin[0]+(e.clientX-r.left)/r.width*g.width*g.resolution,g.origin[1]+(1-(e.clientY-r.top)/r.height)*g.height*g.resolution]);});
 document.getElementById('stop').onclick=()=>mission(null);
 setInterval(update,100);update();''')

# This page has one input: current scan returns, never the accumulated map.
PAGE = PAGE.replace('<option value="grid">合成地图</option><option value="local_grid">局部地图</option><option value="global_grid">全局地图</option>', '<option value="current_obstacle_grid">当前雷达障碍回波</option>')
PAGE = PAGE.replace('黑色为实际输出的二维命中，不是自由空间分类。网格外和白色区域不保证可通行。旧地图停更时会撤销。', '黑点为当前扫描经高度过滤后的雷达回波，无历史累计；白色不代表可通行。')
PAGE = PAGE.replace(' const w=s.map_window;', ' const w=null;')
PAGE = PAGE.replace("'layer').value}", "'layer').value}")


def snapshot():
    value = request(ORIGIN, 'robots/sentry/navigation')
    if NATIVE_OUTPUT is not None:
        native = read_native_output(NATIVE_OUTPUT).get('snapshot') or {}
        # Keep the official runtime identity for mission authorization.
        value['snapshot'] = native
        value['available'] = native.get('state') == 'tracking'
    s = value.get('snapshot') or {}
    for key in ('pointcloud', 'trajectory', 'support_grid', 'denoise', 'grid', 'local_grid', 'global_grid', 'map_window'):
        s.pop(key, None)
    if s.get('state') == 'tracking' and not s.get('current_obstacle_grid'):
        raise ValueError('current scan unavailable; refusing historical map fallback')
    return value


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        try:
            if self.path == '/':
                data, mime = PAGE.encode(), 'text/html; charset=utf-8'
            elif self.path == '/snapshot':
                value = snapshot()
                data, mime = json.dumps(value).encode(), 'application/json'
            else:
                self.send_error(404); return
            self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
        except (OSError,ValueError) as e:
            self.send_error(503,str(e))

    def do_POST(self):
        try:
            if self.path != '/mission':
                self.send_error(404); return
            if self.headers.get('Origin') not in (None,'http://127.0.0.1:17906','http://localhost:17906'):
                self.send_error(403); return
            length=int(self.headers.get('Content-Length','0'))
            if not 0<length<=65536: raise ValueError('invalid request size')
            value=request(ORIGIN,'robots/sentry/navigation/mission',json.loads(self.rfile.read(length)))
            self.send_response(200);self.send_header('Content-Type','application/json');self.end_headers();self.wfile.write(json.dumps(value).encode())
        except (OSError,ValueError) as e:
            self.send_error(400,str(e))

    def log_message(self,*_):
        pass


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native-output', type=Path, help='Explicit own-lab public navigation output')
    args = parser.parse_args()
    NATIVE_OUTPUT = args.native_output
    ThreadingHTTPServer(('127.0.0.1',17906),Handler).serve_forever()
