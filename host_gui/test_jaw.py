import tkinter as tk
import unittest
from unittest.mock import patch
from dashboard import Dashboard
from protocol import encode_jaw, encode_target, jog_target
from types import SimpleNamespace
from serial_link import SerialLink


class JawTests(unittest.TestCase):
    def setUp(self):
        root = tk.Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        self.app = Dashboard(root)
        self.addCleanup(root.after_cancel, self.app.timer)
        self.link = SerialLink("mock")
        self.link.connected = True
        self.app.link = self.link
        self.bar = self.app.jaw
        self.feedback("jaw=0")

    def feedback(self, extra):
        for i in range(1,5):
            self.app.receive(f"[SERVO] 500 DONE axis={i:02d} pos={i} target=0 axes=4 ref=unset home=0 {extra}")

    def test_speed_live(self):
        self.app.change_speed(150)
        self.assertIsNone(self.link._speed)
        self.feedback("jaw=0 speed=125")
        self.assertEqual(self.app.speed.get(),125)
        self.assertIsNone(self.link._speed)
        self.link.target(b"HOLD w\r\n",2)
        self.app.change_speed(150)
        self.assertEqual(self.link._speed,b"SPEED 150\r\n")
        self.assertEqual(self.link._targets,{2:b"HOLD w\r\n"})
        with self.assertRaises(ValueError): self.link.set_speed(251)

    def test_independent(self):
        for p in self.app.panels:
            self.assertEqual(p.sample.position, p.axis)
            p.value.set(str(10*p.axis))
            p.send()
            self.assertEqual(self.link._targets[p.axis], encode_target(10*p.axis,p.axis))

    def test_pair_and_stop(self):
        self.bar.values[0].set(2)
        self.bar.values[1].set(-1)
        self.assertFalse(self.link._targets)
        self.assertIn("M3 +1.0°  M4 +3.0°", self.bar.preview["text"])
        self.bar.send()
        self.assertEqual(self.link._targets, {34:b"JAW 2.00 -1.00\r\n"})
        self.bar.stop()
        self.assertFalse(self.link._targets)
        self.assertEqual(self.link._stops, {3,4})

    def test_old_firmware_and_pair_busy(self):
        self.feedback("")
        self.bar.values[0].set(2)
        self.bar.send()
        self.assertFalse(self.link._targets)
        self.feedback("jaw=1")
        self.assertEqual([p.enabled for p in self.app.panels], [True,True,False,False])
        self.app.panels[2].send()
        self.assertFalse(self.link._targets)

    def test_ranges(self):
        for i,(lo,hi) in enumerate(((-150,150),(-60,60),(-80,80),(-80,80)),1):
            for value in (lo,0,hi):
                self.assertEqual(encode_target(value,i),f"AA{i:02d}{value:.2f}\r\n".encode())
            for value in (lo-.1,hi+.1):
                with self.assertRaises(ValueError): encode_target(value,i)

    def test_zero_actions(self):
        with patch("dashboard.messagebox.askokcancel",return_value=True):
            self.app.reference_action(True)
            self.assertFalse(self.link._targets)
            self.app.reference_action(False)
            self.assertEqual(self.link._targets,{0:b"MARKZERO\r\n"})
            self.app.stop_all()
            self.assertFalse(self.link._targets)
            self.link._stop_pending=False
            self.feedback("jaw=0 ref=saved")
            self.app.reference_action(True)
            self.assertEqual(self.link._targets,{0:b"HOME\r\n"})
            self.app.stop_all()
            self.feedback("jaw=0 ref=lost")
            self.app.reference_action(True)
            self.assertFalse(self.link._targets)

    def test_negative_and_preview(self):
        p=self.app.panels[1]
        p.scales[-1][0].set(-45)
        self.assertEqual(p.target(),-45)
        self.assertFalse(self.link._targets)
        p.send()
        self.assertEqual(self.link._targets[2],b"AA02-45.00\r\n")
        self.app.receive("[SERVO] 600 DONE axis=03 pos=79 target=79 axes=4 ref=saved home=0 jaw=0")
        self.bar.values[0].set(3)
        self.bar.send()
        self.assertNotIn(34,self.link._targets)

    def test_keys(self):
        for k, target in {"1":(1,5),"2":(1,-5),"w":(2,5),"s":(2,-5),
                          "a":(34,(0,5)),"d":(34,(0,-5)),
                          "q":(34,(5,0)),"e":(34,(-5,0))}.items():
            self.assertEqual(jog_target(k,[0]*4),target)
        for pos,k in (([150,60,80,80],"1wqad"),([-150,-60,-80,-80],"2sead")):
            for ch in k: self.assertIsNone(jog_target(ch,pos))
        self.assertEqual(jog_target("2",[150,0,0,0]),(1,145))
        self.assertEqual(jog_target("a",[0,0,79,0]),(34,(0,1)))
        self.assertEqual(jog_target("s",[0,-59,0,0]),(2,-60))

    @unittest.skipUnless(__import__("sys").platform=="win32","Windows Tk modifiers")
    def test_numlock(self):
        self.app.toggle_keys()
        e=SimpleNamespace(keysym="KP_2",widget=self.app.root,state=8)
        for e.state in (8|4,8|0x20000):
            self.app.key_press(e)
            self.assertFalse(self.link._targets)
        e.state=8
        self.app.key_press(e)
        self.assertEqual(self.link._targets[1],encode_target(-4,1))
        self.app.key_release(e)
        self.assertIsNone(self.app.active_key)
        self.app.keys_off()

    def test_keyboard_events(self):
        app=self.app
        e=SimpleNamespace(keysym="2",widget=app.root,state=0)
        app.key_press(e)
        self.assertFalse(self.link._targets)
        app.toggle_keys()
        e.widget=app.panels[0].entry
        app.key_press(e)
        self.assertFalse(self.link._targets)
        e.widget=app.root
        app.key_press(e)
        self.assertEqual(self.link._targets[1],encode_target(-4,1))
        self.link._targets.clear()
        app.key_until=0
        app.key_press(e)
        self.assertFalse(self.link._targets)
        app.key_release(e)
        e.keysym="Q"
        app.key_press(e)
        self.assertEqual(self.link._targets[34],encode_jaw(5,0))
        app.stop_all()
        self.assertFalse(app.keys_on)
        self.assertFalse(self.link._targets)

    def test_hold_release(self):
        self.feedback("jaw=0 jog=1")
        self.app.toggle_keys()
        e=SimpleNamespace(keysym="w",widget=self.app.root,state=0)
        self.app.key_press(e)
        self.assertEqual(self.link._targets[2],encode_target(7,2))
        self.app.root.after_cancel(self.app.repeat_timer)
        self.app.repeat_key()
        self.assertEqual(self.link._targets[2],b"HOLD w\r\n")
        self.app.key_release(e)
        self.assertIsNone(self.app.repeat_timer)
        self.assertFalse(self.link._targets)
        self.assertEqual(self.link._stops,{2})

    def test_hold_jaws_and_blur(self):
        self.feedback("jaw=0 jog=1")
        self.app.toggle_keys()
        e=SimpleNamespace(keysym="a",widget=self.app.root,state=0)
        self.app.key_press(e)
        self.app.root.after_cancel(self.app.repeat_timer)
        self.app.repeat_key()
        self.feedback("jaw=1 jog=1")
        self.assertEqual(self.link._targets[34],b"HOLD a\r\n")
        with patch.object(self.app.root,"focus_displayof",return_value=None):
            self.app.check_focus()
        self.assertFalse(self.app.keys_on)
        self.assertFalse(self.link._targets)
        self.assertEqual(self.link._stops,{3,4})

    def test_boundary_no_command(self):
        self.app.toggle_keys()
        self.app.receive("[SERVO] 600 DONE axis=01 pos=-150 target=-150 axes=4 ref=saved home=0 jaw=0 jog=1")
        self.app.key_press(SimpleNamespace(keysym="2",widget=self.app.root,state=0))
        self.assertFalse(self.link._targets)
        self.assertIsNone(self.app.repeat_timer)

    def test_home_restores_keys(self):
        def line(i, home):
            self.app.receive(f"[SERVO] 600 DONE axis={i:02d} pos=0 target=0 axes=4 ref=saved home={home} jaw=0 jog=1")
        for i in range(1,5): line(i,0)
        self.app.update_reference()
        self.app.toggle_keys()
        self.assertTrue(self.app.keys_on)
        self.assertEqual(str(self.app.home["state"]),"normal")
        with patch("dashboard.messagebox.askokcancel",return_value=True):
            self.app.reference_action(True)
        self.assertFalse(self.app.keys_on)
        self.assertEqual(self.link._targets[0],b"HOME\r\n")
        for i in range(1,5): line(i,1)
        self.app.update_reference()
        self.assertEqual(self.app.reference["text"],"正在全部回零")
        for i in range(1,5): line(i,0)
        self.app.update_reference()
        self.assertEqual(self.app.reference["text"],"零位及角度已保存")
        self.assertTrue(self.app.keys_on)

    def test_steps(self):
        for g,y in ((0,0),(3,3),(0,-6),(float("nan"),1)):
            with self.assertRaises(ValueError):
                encode_jaw(g,y)
        for g,y in ((5,0),(-5,0),(0,5),(0,-5)):
            self.assertEqual(encode_jaw(g,y), f"JAW {g:.2f} {y:.2f}\r\n".encode())
