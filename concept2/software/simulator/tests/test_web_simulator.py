import json
from pathlib import Path
import sys
import threading
import unittest
import urllib.request
import urllib.error
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motor_control import MotorCalibration
from web_simulator import Simulation, make_server


class ViewerServiceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = Simulation([MotorCalibration(i) for i in range(1, 6)])
        cls.server = make_server(cls.sim, 0)
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.url = f'http://127.0.0.1:{cls.server.server_port}'

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join()

    def post(self, data):
        request = urllib.request.Request(self.url+'/api/command', json.dumps(data).encode(), {'Content-Type':'application/json','Origin':self.url})
        with urllib.request.urlopen(request) as response:
            return json.load(response)

    def test_geometry_uploaded_once_and_rig_ranges(self):
        with urllib.request.urlopen(self.url+'/api/model') as response:
            meta=json.load(response)
        self.assertEqual(len(meta['parts']),22)
        self.assertEqual(sum(p['count'] for p in meta['parts']),17524*3)
        self.assertEqual(len(self.sim.geometry),17524*3*6*4)
        data=np.frombuffer(self.sim.geometry,dtype='<f4').reshape(-1,6)
        self.assertTrue(np.isfinite(data).all())
        np.testing.assert_allclose(np.linalg.norm(data[:,3:],axis=1),1,atol=1e-5)

    def test_scrub_interrupts_motion_and_solve_still_uses_python(self):
        self.post({'action':'solve','target':[220,80,220],'pitch':90,'roll':0})
        result=self.post({'action':'preview','q':[20,30,-40,10,50]})
        self.assertFalse(result['moving'])
        self.assertEqual(result['q'],[20,30,-40,10,50])
        result=self.post({'action':'home'})
        self.assertTrue(result['moving'])
        result=self.post({'action':'stop'})
        self.assertFalse(result['moving'])

    def test_rejected_targets_do_not_replace_pose_or_plan(self):
        self.post({'action':'preview','q':[10,20,-30,10,0]})
        with self.assertRaises(urllib.error.HTTPError) as error:
            self.post({'action':'solve','target':[10000,0,0],'pitch':90,'roll':0})
        self.assertEqual(error.exception.code,400)
        error.exception.close()
        np.testing.assert_array_equal(self.sim.controller.q,[10,20,-30,10,0])
        self.assertIsNone(self.sim.controller.motion)

    def test_assets_are_local_and_unknown_routes_rejected(self):
        for route in ('/','/viewer.js','/math.js','/geometry.bin'):
            with urllib.request.urlopen(self.url+route) as response:
                self.assertEqual(response.status,200)
        with self.assertRaises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(self.url+'/../../calibration.json')
        error.exception.close()

    def test_head_coordinates_automatically_solve_body_and_preserve_roll(self):
        self.post({'action':'preview','q':[0,0,0,0,35]})
        for target in ([0,0,400], [100,0,350], [220,80,220], [225,85,220]):
            result=self.post({'action':'position_preview','target':target})
            np.testing.assert_allclose(result['grip'],target,atol=1e-5)
            self.assertEqual(result['q'][4],35)
            self.assertFalse(result['moving'])
            self.assertEqual(result['target'],target)
        before=self.sim.controller.q.copy()
        with self.assertRaises(urllib.error.HTTPError) as error:
            self.post({'action':'position_preview','target':[10000,0,0]})
        error.exception.close()
        np.testing.assert_array_equal(self.sim.controller.q,before)
