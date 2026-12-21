import sys
from pathlib import Path
import unittest
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hardware import (FeetechPositionBus, HardwareSession, HardwareError,
                      bench_calibration, feedback_pose, calibration_limits)
from motor_control import Controller, motor_commands
from arm_model import fk, ik_position


class FakeSDK:
    COMM_SUCCESS = 0

    def __init__(self):
        self.regs = {(sid,a):v for sid in range(1,5) for a,v in {9:0,11:4095,18:12,33:0,40:0,56:2048,62:125,63:25}.items()}
        self.writes, self.groups, self.blocks = [], [], []
        self.closed = False
        self.error_sid = None
        self.missing = None
        self.group_result = 0

    def PortHandler(self, _):
        return SimpleNamespace(openPort=lambda:True,setBaudRate=lambda _:True,
                               closePort=lambda:setattr(self,'closed',True),
                               ser=SimpleNamespace(reset_input_buffer=lambda:None))

    def PacketHandler(self, _):
        def read(port,sid,address):
            return self.regs.get((sid,address),0), (-1 if sid==self.error_sid else 0), 0
        def write(port,sid,address,value):
            self.writes.append((sid,address,value));self.regs[sid,address]=value
            return (0,0)
        def write_block(port,sid,address,length,data):
            self.blocks.append((sid,address,list(data)))
            self.regs[sid,40]=data[0]
            if data[0]:self.regs[sid,56]=data[2]+256*data[3]
            return (0,0)
        return SimpleNamespace(writeTxRx=write_block,ping=lambda p,s:(777,-1 if s==self.missing else 0,0),
                               read1ByteTxRx=read,read2ByteTxRx=read,write1ByteTxRx=write,write2ByteTxRx=write,
                               getTxRxResult=lambda s:f'communication {s}',getRxPacketError=lambda e:f'device {e}')

    def GroupSyncWrite(self, port, packet, address, length):
        rows={}
        def add(sid,data):rows[sid]=list(data);return True
        def send():
            self.groups.append((address,length,dict(rows)))
            for sid,row in rows.items():
                self.regs[sid,40]=row[0]
                if row[0]:
                    self.regs[sid,56]=row[2]+256*row[3]
            return self.group_result
        return SimpleNamespace(addParam=add,txPacket=send,clearParam=rows.clear)


class HardwareTests(unittest.TestCase):
    def connect(self):
        sdk=FakeSDK();return sdk,FeetechPositionBus('fake',sdk=sdk)

    def test_connection_is_read_only_and_four_ids_required(self):
        sdk,bus=self.connect()
        self.assertEqual(sdk.writes,[]);self.assertEqual(sdk.groups,[])
        self.assertEqual([r['id'] for r in bus.feedback],[1,2,3,4])
        bus.close();self.assertTrue(sdk.closed)
        sdk=FakeSDK();sdk.missing=4
        with self.assertRaises(HardwareError):FeetechPositionBus('fake',sdk=sdk)
        self.assertTrue(sdk.closed);self.assertEqual(sdk.writes,[])

    def test_wrong_mode_rejected_without_modification(self):
        sdk=FakeSDK();sdk.regs[3,33]=1
        with self.assertRaises(HardwareError):FeetechPositionBus('fake',sdk=sdk)
        self.assertEqual(sdk.writes,[])

    def test_capture_initial_positions_and_disabled_fifth_axis(self):
        sdk,bus=self.connect();sdk.regs[2,56]=353;sdk.regs[3,56]=165;sdk.regs[4,56]=137
        feedback=bus.read_feedback();motors=bench_calibration(feedback)
        self.assertFalse(motors[4].enabled)
        np.testing.assert_array_equal(feedback_pose(feedback,motors),np.zeros(5))
        self.assertEqual(motor_commands(np.zeros(5),motors),[(1,2048),(2,353),(3,165),(4,137)])
        limits=calibration_limits(motors)
        self.assertEqual(limits[4].tolist(),[0,0])
        self.assertGreater(limits[3,0],-13)
        result=ik_position([0,0,400],limits=limits)
        self.assertIsNotNone(result.best)
        np.testing.assert_allclose(fk(result.best)[-1],[0,0,400],atol=1e-5)
        motor_commands(result.best,motors)

    def test_enable_stages_exact_encoder_positions_before_torque(self):
        sdk,bus=self.connect();motors=bench_calibration(bus.feedback)
        q=bus.arm_at_current(motors)
        self.assertTrue(bus.armed)
        address,length,rows=sdk.groups[0]
        self.assertEqual((address,length),(40,8))
        self.assertEqual(rows[1],[0,10,0,8,0,0,250,0])
        self.assertEqual(sdk.groups[1][2][1],[1,10,0,8,0,0,250,0])
        self.assertEqual(sdk.writes,[])
        c=Controller(bus,motors,q)
        c.move([2,2,2,2,0],0,speed=10,acceleration=20)
        c.tick(10)
        self.assertEqual(set(sdk.groups[-1][2]),{1,2,3,4})
        self.assertNotIn(5,sdk.groups[-1][2])
        bus.close()
        self.assertEqual(sdk.writes[-4:],[(i,40,0) for i in range(1,5)])

    def test_no_output_before_enable_and_no_wrong_id_or_bad_position(self):
        sdk,bus=self.connect()
        for commands in ([(i,2048) for i in range(1,5)],[(i,2048) for i in range(1,6)],[(i,5000) for i in range(1,5)]):
            with self.assertRaises((HardwareError,ValueError)):bus.write_positions(commands)
        self.assertEqual(sdk.groups,[])

    def test_sync_error_and_feedback_failure_stop_output(self):
        sdk=FakeSDK();session=HardwareSession(lambda p:FeetechPositionBus(p,sdk=sdk))
        session.connect('fake');c=session.enable_bench()
        sdk.group_result=-1;c.move([2,2,2,2,0],0)
        session.last_feedback=100;session.last_browser=1
        session.tick(1)
        self.assertIsNotNone(session.fault)
        self.assertFalse(session.live)
        self.assertEqual(sdk.writes[-4:],[(i,40,0) for i in range(1,5)])

    def test_browser_watchdog_holds_and_discards_queued_motion(self):
        sdk=FakeSDK();session=HardwareSession(lambda p:FeetechPositionBus(p,sdk=sdk))
        session.connect('fake');c=session.enable_bench()
        c.move([5,0,0,0,0],0);c.move([10,0,0,0,0],0)
        session.last_browser=0;session.last_feedback=10
        session.tick(2)
        self.assertTrue(session.watchdog_stopped)
        self.assertIsNone(c.motion);self.assertIsNone(c.pending)
        self.assertTrue(session.live)
        self.assertIsNone(session.fault)

    def test_encoder_failure_releases_all_motors(self):
        sdk=FakeSDK();session=HardwareSession(lambda p:FeetechPositionBus(p,sdk=sdk))
        session.connect('fake');session.enable_bench()
        sdk.error_sid=3;session.last_feedback=0;session.last_browser=100
        session.tick(100)
        self.assertIsNotNone(session.fault);self.assertFalse(session.live)
        self.assertEqual(sdk.writes[-4:],[(i,40,0) for i in range(1,5)])


class IntegratedHardwareTests(unittest.TestCase):
    def test_ui_connection_and_streaming_do_not_jump_simulated_preview(self):
        from unittest.mock import patch
        from motor_control import load_calibration
        from web_simulator import Simulation, HERE
        sdk=FakeSDK();sim=Simulation(load_calibration(HERE/'calibration.json'))
        sim.command({'action':'preview','q':[30,20,40,15,90]})
        sim.hardware.factory=lambda p:FeetechPositionBus(p,sdk=sdk)
        with patch('web_simulator.usb_ports',return_value=[{'device':'fake'}]):
            sim.command({'action':'hardware_connect','device':'fake'})
        self.assertEqual(sdk.groups,[]);self.assertEqual(sdk.writes,[])
        state=sim.command({'action':'hardware_enable_bench'})
        np.testing.assert_array_equal(state['q'],np.zeros(5))
        self.assertEqual(len(state['motors']),4)
        self.assertTrue(state['hardware']['live'])
        self.assertFalse(sim.controller.motors[4].enabled)
        initial=len(sdk.groups)
        state=sim.command({'action':'position_preview','target':[0,0,420]})
        self.assertTrue(state['moving'])
        np.testing.assert_array_equal(state['q'],np.zeros(5))
        self.assertEqual(len(sdk.groups),initial)  # command only plans; timed loop owns output
        with self.assertRaises(ValueError):
            sim.command({'action':'preview','q':[0,0,0,0,10]})
        sim.command({'action':'stop'})
        self.assertIsNone(sim.controller.motion)
        sim.command({'action':'hardware_disconnect'})
        self.assertFalse(sim.hardware_active)
        self.assertTrue(sdk.closed)

    def test_disabled_motor_cannot_change_angle(self):
        sdk=FakeSDK();bus=FeetechPositionBus('fake',sdk=sdk)
        motors=bench_calibration(bus.feedback)
        with self.assertRaises(ValueError):motor_commands([0,0,0,0,20],motors)
        self.assertEqual(sdk.groups,[])


    def test_live_speed_clamped_to_twenty_degrees_per_second(self):
        from unittest.mock import patch
        from motor_control import load_calibration, plan
        from web_simulator import Simulation, HERE
        sdk=FakeSDK();sim=Simulation(load_calibration(HERE/'calibration.json'))
        sim.hardware.factory=lambda p:FeetechPositionBus(p,sdk=sdk)
        with patch('web_simulator.usb_ports',return_value=[{'device':'fake'}]):
            sim.command({'action':'hardware_connect','device':'fake'})
        sim.command({'action':'hardware_enable_bench'})
        goal=[40,0,0,0,0]
        result=sim.command({'action':'preview','q':goal,'speed':100})
        self.assertAlmostEqual(sim.controller.motion.duration,plan([0]*5,goal,speed=20,acceleration=20).duration)
        self.assertEqual(result['hardware']['max_speed_deg'],20)
        sim.command({'action':'hardware_disconnect'})

    def test_explicit_disconnect_releases_a_readonly_connection_with_torque_on(self):
        sdk=FakeSDK()
        for sid in range(1,5):sdk.regs[sid,40]=1
        session=HardwareSession(lambda p:FeetechPositionBus(p,sdk=sdk))
        session.connect('fake')
        self.assertEqual(sdk.writes,[])
        session.disconnect(release=True)
        self.assertEqual(sdk.writes,[(i,40,0) for i in range(1,5)])
        self.assertTrue(sdk.closed)
