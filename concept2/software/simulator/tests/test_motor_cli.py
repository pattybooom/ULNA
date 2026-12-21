import contextlib
import io
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from move_motor import MotorClient


class FakeClient(MotorClient):
    def __init__(self):
        self.commands=[]
        self.current={'q':[10.,20.,30.,40.,0.], 'moving':False,
                      'hardware':{'live':True,'fault':None,'limits':[[-60,60]]*4+[[0,0]]}}
    def state(self):return self.current
    def command(self,action,**data):
        self.commands.append((action,data))
        if action=='preview':self.current['q']=data['q'].copy()
        return self.current


class MotorCLITests(unittest.TestCase):
    def test_relative_move_changes_only_requested_joint_and_holds(self):
        client=FakeClient()
        with contextlib.redirect_stdout(io.StringIO()):client.move(1,20,20)
        self.assertEqual(client.commands[0],('preview',{'q':[30.,20.,30.,40.,0.],'speed':20}))
        self.assertEqual(client.commands[-1],('stop',{}))

    def test_fault_is_reported_without_silently_reenabling(self):
        client=FakeClient();client.current['hardware']['live']=False
        client.current['hardware']['fault']='USB feedback lost'
        with self.assertRaisesRegex(RuntimeError,'USB feedback lost'):client.move(1,20)
        self.assertEqual(client.commands,[])

    def test_range_rejection_sends_no_move(self):
        client=FakeClient()
        with self.assertRaisesRegex(RuntimeError,'bench range'):client.move(1,100)
        self.assertEqual(client.commands,[])


    def test_direct_usb_move_addresses_only_one_id_and_releases_torque(self):
        from test_hardware import FakeSDK
        from move_motor import SingleMotor
        sdk=FakeSDK();motor=SingleMotor('fake',1,sdk=sdk)
        try:
            with contextlib.redirect_stdout(io.StringIO()):motor.move(.1,20)
            self.assertTrue(sdk.blocks)
            self.assertEqual({row[0] for row in sdk.blocks},{1})
            self.assertEqual(sdk.blocks[0],(1,40,[0,10,0,8,0,0,250,0]))
            self.assertEqual(sdk.regs[1,40],0)
            for sid in (2,3,4):self.assertEqual(sdk.regs[sid,56],2048)
        finally:motor.close()

    def wheel_stub(self):
        from move_motor import SingleMotor
        motor=SingleMotor.__new__(SingleMotor)
        motor.sid=1;motor.saved=None;motor.saved_mode_lock=None;motor.touched=False
        regs={33:0,41:10,46:250,55:1}
        motor.read=lambda addr,size=1:regs[addr]
        motor.writes=[];motor.packets=[];motor.cursor=4000;motor.running=False
        def write(addr,value,size=1):
            motor.writes.append((addr,value,size));regs[addr]=value
            if addr==40 and value==0:motor.running=False
        motor.write=write
        def position():
            if motor.running:motor.cursor=(motor.cursor+64*motor.direction)%4096
            return motor.cursor
        motor.position=position
        def wheel(direction,speed):
            motor.packets.append((direction,speed));motor.direction=direction;motor.running=True
        motor.wheel_packet=wheel
        return motor,regs

    def test_full_turn_counts_encoder_wrap_and_restores_settings(self):
        from unittest.mock import patch
        for degrees in (360,-360):
            motor,regs=self.wheel_stub()
            with contextlib.redirect_stdout(io.StringIO()),patch('move_motor.time.sleep'):
                actual=motor.turn(degrees,50)
            self.assertAlmostEqual(actual,degrees)
            self.assertEqual(regs[33],0);self.assertEqual(regs[55],1)
            self.assertFalse(motor.running);self.assertEqual(regs[40],0)
            self.assertTrue(all(s<=50 for _,s in motor.packets))
            self.assertEqual(motor.packets[0],(1 if degrees>0 else -1,50))

    def test_full_turn_failure_stops_and_restores_mode(self):
        from unittest.mock import patch
        motor,regs=self.wheel_stub()
        def fail(direction,speed):raise RuntimeError('transmission failed')
        motor.wheel_packet=fail
        with contextlib.redirect_stdout(io.StringIO()),patch('move_motor.time.sleep'):
            with self.assertRaisesRegex(RuntimeError,'transmission failed'):motor.turn(360,50)
        self.assertEqual(regs[33],0);self.assertEqual(regs[40],0)
        self.assertFalse(motor.touched)
