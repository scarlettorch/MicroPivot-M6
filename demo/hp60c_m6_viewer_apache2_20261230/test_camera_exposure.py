# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Exposure transactions and failure handling; no physical camera or GUI."""
import argparse
import subprocess
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import camera_exposure as exposure


class Controls:
    def __init__(self):
        self.mode=8;self.time=100;self.writes=[];self.wrong_readback=False
    def get(self,selector,size,request=0x81):
        if selector==2:return self.mode if request==0x81 else 0x0b
        if request!=0x81:return {0x82:1,0x83:400,0x84:1}[request]
        return self.time+1 if self.wrong_readback and self.mode==1 else self.time
    def set(self,selector,size,value):
        self.writes.append((selector,value))
        if selector==2:self.mode=value
        else:self.time=value


class ExposureTests(unittest.TestCase):
    def args(self,*argv):
        parser=argparse.ArgumentParser();exposure.add_exposure_arguments(parser)
        return exposure.validate_exposure_arguments(parser,parser.parse_args(argv))
    def test_default_has_no_usb_access(self):
        with patch.object(exposure,'_run_exposure_worker',side_effect=AssertionError('unexpected USB access')):
            exposure.configure_rgb_exposure(self.args())
    def test_milliseconds_and_conflict(self):
        self.assertEqual(self.args('--exposure-ms','10.1').exposure_ms,10.1)
        self.assertEqual(self.args('--exposure','10').exposure_ms,10.)
        for value in ['0','-1','nan','inf','0.15']:
            with self.assertRaises(argparse.ArgumentTypeError):exposure.exposure_ms(value)
        with self.assertRaises(SystemExit):self.args('--exposure-ms','10','--auto-exposure','on')
    def test_manual_mode_and_verified_units(self):
        usb=Controls()
        self.assertEqual(exposure.configure_controls(usb,7.5,None),(1,7.5))
        self.assertEqual(usb.writes,[(2,1),(4,75)])
    def test_out_of_range_does_not_change_camera(self):
        usb=Controls()
        with self.assertRaises(exposure.ExposureError):exposure.configure_controls(usb,50.,None)
        self.assertEqual(usb.writes,[])
    def test_readback_mismatch_restores_previous_state(self):
        usb=Controls();usb.wrong_readback=True
        with self.assertRaisesRegex(exposure.ExposureError,'readback mismatch'):
            exposure.configure_controls(usb,8.,None)
        self.assertEqual((usb.mode,usb.time),(8,100))
    def test_explicit_auto_and_manual_keep_time(self):
        for automatic,expected in [('on',8),('off',1)]:
            usb=Controls()
            self.assertEqual(exposure.configure_controls(usb,None,automatic),(expected,10.))
            self.assertEqual(usb.writes,[(2,expected)])
    def test_fixed_exposure_with_shutter_priority_firmware(self):
        usb=Controls();original=usb.get
        with patch.object(usb,'get',side_effect=lambda selector,size,request=0x81:
                          6 if selector==2 and request==0x84 else original(selector,size,request)):
            self.assertEqual(exposure.configure_controls(usb,10.,None),(4,10.))
        self.assertEqual(usb.writes,[(2,4),(4,100)])
    def test_shutter_priority_readback_failure_restores_old_time_and_auto(self):
        usb=Controls();usb.mode=2;original=usb.get
        def get(selector,size,request=0x81):
            if selector==2 and request==0x84:return 6
            if selector==4 and request==0x81 and usb.mode==4 and usb.time!=100:return usb.time+1
            return original(selector,size,request)
        with patch.object(usb,'get',side_effect=get):
            with self.assertRaisesRegex(exposure.ExposureError,'readback mismatch'):
                exposure.configure_controls(usb,8.,None)
        self.assertEqual((usb.mode,usb.time),(2,100))
    def test_timeout_stops_before_any_write(self):
        usb=Controls()
        with patch.object(usb,'get',side_effect=exposure.ExposureError('timeout')):
            with self.assertRaises(exposure.ExposureError):exposure.configure_controls(usb,10.,None)
        self.assertEqual(usb.writes,[])
    def test_terminal_parsed_instead_of_fixed_unit(self):
        interface=bytes([9,4,3,0,1,14,1,0,0])
        terminal=bytes([18,0x24,2,7,1,2,0,0,0,0,0,0,0,0,3,10,0,0])
        self.assertEqual(exposure.camera_terminal(interface+terminal),(3,7))
        with self.assertRaises(exposure.ExposureError):exposure.camera_terminal(bytes([0,0]))

    def test_total_timeout_does_not_wait_forever_for_killed_usb_worker(self):
        with patch.object(exposure.subprocess,'Popen') as launch,patch.object(exposure.os,'killpg') as kill:
            launch.return_value.pid=12345
            launch.return_value.wait.side_effect=[subprocess.TimeoutExpired('worker',.01),
                                                 subprocess.TimeoutExpired('worker',.25)]
            with self.assertRaisesRegex(exposure.ExposureError,'exceeded'):
                exposure._run_exposure_worker(self.args('--exposure-ms','10'),timeout=.01)
            self.assertEqual(launch.return_value.wait.call_count,2)
            self.assertEqual(launch.return_value.wait.call_args_list[1].kwargs['timeout'],.25)
            kill.assert_called_once_with(12345,exposure.signal.SIGKILL)

    def test_failure_continues_by_default_and_strict_mode_stops(self):
        args=self.args('--exposure-ms','10')
        with patch.object(exposure,'_run_exposure_worker',side_effect=exposure.ExposureError('simulated timeout')):
            exposure.configure_rgb_exposure(args)
            self.assertEqual(args.exposure_status,'unconfirmed')
            args.exposure_required='on'
            with self.assertRaisesRegex(exposure.ExposureError,'camera startup stopped'):
                exposure.configure_rgb_exposure(args)

    def test_failed_optional_exposure_still_starts_sdk_and_marks_preview(self):
        import hp60c_live_view as viewer
        import numpy as np
        args=self.args('--exposure-ms','10');args.bridge='bridge';args.config='config'
        args.measurement_panel=False
        with patch.object(exposure,'_run_exposure_worker',side_effect=exposure.ExposureError('simulated timeout')):
            with patch.object(viewer.subprocess,'Popen') as start:
                process,pipe=viewer.start_sdk(args)
                pipe.close();start.assert_called_once()
        image=np.full((80,320,3),180,np.uint8)
        display=viewer.rgb_display_frame(image,[],args)
        self.assertTrue(np.any(image!=display))
        np.testing.assert_array_equal(image[:40],display[:40])

    def test_strict_without_request_is_rejected(self):
        with self.assertRaises(SystemExit):self.args('--exposure-required','on')


if __name__=='__main__':unittest.main(verbosity=2)
