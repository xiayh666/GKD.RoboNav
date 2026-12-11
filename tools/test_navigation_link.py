import math
from pathlib import Path
import socket
import struct
import sys
import time
import unittest
sys.path.insert(0, str(Path(__file__).parent))
from navigation_link import NavigationLink, command_packet

class Tests(unittest.TestCase):
    # 原生报文是0x37加两个小端float，逆变换后恰好得到底盘右/前速度。
    def test_native_wire_and_current_yaw_transform(self):
        for yaw, relative in [(0., 0.), (.6, -.4), (-1., 2.)]:
            packet = command_packet([.6, .2], yaw, relative)
            self.assertEqual(len(packet), 9)
            header, x, y = struct.unpack('<Bff', packet)
            self.assertEqual(header, 0x37)
            self.assertAlmostEqual(math.cos(relative)*x+math.sin(relative)*y, math.sin(yaw)*.6-math.cos(yaw)*.2, places=6)
            self.assertAlmostEqual(-math.sin(relative)*x+math.cos(relative)*y, math.cos(yaw)*.6+math.sin(yaw)*.2, places=6)

    # 真实UDP与假的CAN：独立接管、真实来源回显、取消及过期归零，不打开宿主CAN。
    def test_independent_claim_status_and_stale_zero_velocity(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(('127.0.0.1', 0));server.settimeout(.1)
        reader, writer = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        config = {'control_port':server.getsockname()[1], 'navigation_port':0, 'feedback_bus':'unused', 'yaw_feedback_id':517, 'encoder_counts':8192, 'yaw_zero_rad':0}
        link = NavigationLink(config, [0.,0.,0.], can_socket=reader)
        frame = {'generation':[1]*16,'source_epoch':1,'resets':0,'sequence':1,'time_ns':100,'state':'tracking','orientation_xyzw':[0.,0.,0.,1.]}
        plan = {**frame,'mission_id':'task-1','state':'following_route','command_world':[.4,0.,0.]}
        def feedback(source=2, state=2):
            server.sendto(struct.pack('<BffB', 0x37, 0., 0., 0), link.socket.getsockname())
            server.sendto(struct.pack('<BBBQ', 0x38, source, state, link.claim_id), link.socket.getsockname())
            writer.send(struct.pack('=IB3x', 517, 8)+struct.pack('>H', 0)+bytes(6))
        def until(predicate, pump=None):
            deadline=time.monotonic()+1
            while time.monotonic()<deadline:
                if pump: pump()
                try:
                    packet,_=server.recvfrom(64)
                    if predicate(packet):return packet
                except socket.timeout:pass
            self.fail('expected native packet not received')
        try:
            link.update(frame, plan)
            first=link.claim_id;self.assertNotEqual(first,0)
            until(lambda p:p[0]==0x38 and struct.unpack('<BQ',p)[1]==first,feedback)
            until(lambda p:p[0]==0x37 and abs(struct.unpack('<Bff',p)[2]-.4)<1e-6,feedback)
            # 只有原生确认导航来源、且初始化完成，才能显示命令已执行。
            for source,state,enabled in [(1,2,False),(2,1,False),(2,2,True)]:
                feedback(source,state);time.sleep(.03)
                view=link.update(frame,plan)
                self.assertEqual(view['command_enabled'],enabled)
                self.assertEqual(view['control_source'],['none','remote','navigation'][source])
            link.update(frame,{'state':'idle'})
            until(lambda p:p==struct.pack('<BQ',0x38,0))
            until(lambda p:p==struct.pack('<Bff',0x37,0.,0.))
            link.update(frame,{**plan,'mission_id':'task-2'})
            self.assertNotEqual(link.claim_id,first)
            # 无新采样时保留导航模式，但速度归零；仅显式取消释放。
            time.sleep(.35)
            second=link.claim_id
            until(lambda p:p==struct.pack('<BQ',0x38,second))
            until(lambda p:p==struct.pack('<Bff',0x37,0.,0.))
            link.update(frame, {'state':'input_stale'}, navigation_mode=True)
            self.assertNotEqual(link.claim_id,0)
            mode_claim = link.claim_id
            link.update(frame, {'state':'recovering'}, navigation_mode=True)
            self.assertEqual(link.claim_id, mode_claim)
            link.update(frame, {'state':'idle'}, navigation_mode=False)
            until(lambda p:p==struct.pack('<BQ',0x38,0))
            link.update(frame, {'state':'planning'}, navigation_mode=True)
            self.assertNotEqual(link.claim_id, mode_claim)
            self.assertNotEqual(link.claim_id,0)
        finally:
            link.close();writer.close();server.close()

if __name__ == '__main__':unittest.main()
