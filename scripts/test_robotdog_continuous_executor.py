import json
from pathlib import Path
import subprocess
import sys
import time
import unittest

from robotdog_continuous_executor import ContinuousExecutor


class Driver:
    def __init__(self): self.calls = []
    def apply(self, vx, yaw): self.calls.append(('apply', vx, yaw))
    def stop(self): self.calls.append(('stop', 0, 0))


def command(seq, vx=10, yaw=0):
    return dict(seq=seq, vx=vx, yaw=yaw, ttl_s=.25)


class ExecutorTests(unittest.TestCase):
    def test_updates_and_renewals_do_not_insert_stops(self):
        d=Driver(); e=ContinuousExecutor(d, 0)
        e.accept(command(1), .01); e.accept(command(2), .1)
        e.accept(command(3, yaw=10), .2); e.accept(command(4, vx=0, yaw=10), .3)
        self.assertEqual(d.calls,[('apply',10,0),('apply',10,10),('apply',0,10)])
        e.accept({'stop':True},.4)
        self.assertEqual(d.calls[-1],('stop',0,0))

    def test_expiry_latches_and_new_packet_cannot_restart(self):
        d=Driver(); e=ContinuousExecutor(d,0);e.accept(command(1),0)
        self.assertFalse(e.tick(.25));self.assertEqual(e.reason,'command_expired')
        self.assertFalse(e.accept(command(2),.3));self.assertEqual(len(d.calls),2)

    def test_faults_stop_active_command(self):
        for bad in [command(1), command(2,vx=float('nan')), command(2,yaw=11), [],
                    {**command(2),'ttl_s':1}, {**command(2),'seq':True}]:
            d=Driver();e=ContinuousExecutor(d,0);e.accept(command(1),0)
            self.assertFalse(e.accept(bad,.1));self.assertEqual(d.calls[-1][0],'stop')

    def test_session_bound_cannot_be_extended_by_renewals(self):
        d=Driver();e=ContinuousExecutor(d,0,max_session_s=.5)
        for i in range(5):e.accept(command(i),i*.1)
        e.tick(.5);self.assertEqual(e.reason,'session_expired')

    def test_partial_driver_failure_attempts_stop(self):
        class Failing(Driver):
            def apply(self,vx,yaw):
                super().apply(vx,yaw);raise OSError('second axis write failed')
        d=Failing();e=ContinuousExecutor(d,0)
        with self.assertRaises(OSError): e.accept(command(1),0)
        self.assertEqual(d.calls[-1][0],'stop');self.assertTrue(e.closed)

    def test_shadow_process_eof(self):
        script=Path(__file__).with_name('robotdog_continuous_executor.py')
        result=subprocess.run([sys.executable,str(script)],input=json.dumps(command(1))+'\n',
                              text=True,capture_output=True,timeout=2,check=True)
        rows=[json.loads(x) for x in result.stdout.splitlines()]
        self.assertEqual(rows[-1]['reason'],'eof');self.assertFalse(rows[0]['hardware'])

    def test_shadow_process_lease_expires_with_stdin_still_open(self):
        script=Path(__file__).with_name('robotdog_continuous_executor.py')
        p=subprocess.Popen([sys.executable,str(script)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE,text=True)
        try:
            self.assertEqual(json.loads(p.stdout.readline())['mode'],'shadow')
            start=time.monotonic();p.stdin.write(json.dumps(command(1))+'\n');p.stdin.flush()
            p.wait(timeout=2)
            rows=[json.loads(x) for x in p.stdout.read().splitlines()]
            self.assertEqual(rows[-1]['reason'],'command_expired')
            apply=next(x for x in rows if x['event']=='would_apply')
            stop=next(x for x in rows if x['event']=='would_stop')
            self.assertGreaterEqual(stop['time_s']-apply['time_s'],.24)
            self.assertLess(stop['time_s']-apply['time_s'],.5)
        finally:
            if p.poll() is None:p.kill();p.wait()
            p.stdin.close();p.stdout.close();p.stderr.close()


if __name__ == '__main__':unittest.main()
