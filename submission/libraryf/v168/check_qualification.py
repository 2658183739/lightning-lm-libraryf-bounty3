"""Synthetic self-checks. No hardware claim and no ROS dependencies."""
import gzip, json, shutil, tempfile, unittest
from pathlib import Path
from unittest.mock import patch
import qualification as q

class Tests(unittest.TestCase):
    def setUp(self):
        d=tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root=Path(d.name)

    def test_busy_interval(self):
        samples=[dict(monotonic_ns=i*200000000,cpu_s=min(4,i/5)) for i in range(61)]
        hit=q.busy(samples,0,12)
        self.assertEqual((hit['seconds'],hit['peak_cores_percent'],hit['longest_ge_95_s']),(12,100.,4))
        for bad in (samples[1:],samples[:-1],samples[::-1],samples+samples[-1:]):
            with self.assertRaises(ValueError):q.busy(bad,0,12)
        self.assertGreater(q.busy(samples[:10]+samples[20:],0,12)['largest_sampling_gap_s'],1.)

    def test_midnight_and_gap(self):
        path=self.root/'log.gz'
        with gzip.open(path,'wt') as f:
            for t in ('23:59:59.900000','00:00:00.100000','00:00:00.701000'):
                f.write('I1220 '+t+' 123 node.cc:5] Odometry sample 1\n')
        hit=q.intervals(path)
        self.assertEqual((hit['n'],hit['over_500ms'],hit['max_ms']),(2,1,601.))

    def test_log_clock_rollback(self):
        path = self.root/'rollback.gz'
        with gzip.open(path,'wt') as f:
            for stamp in ('09:27:47.487380','09:27:46.294615','09:27:46.494615'):
                f.write('I1226 '+stamp+' 123 node.cc:5] Odometry sample 1\n')
        result=q.intervals(path)
        self.assertEqual((result['n'],result['valid'],result['nonpositive']),(2,1,1))
        self.assertEqual((result['over_500ms'],result['max_ms']),(0,200.))
        self.assertLess(result['min_signed_ms'],-1192.)

    def test_aos_host_required(self):
        for key in q.EXPECTED['aos']:
            p=self.root/key;p.mkdir(parents=True);(p/'summary.json').write_text('{}')
        with self.assertRaisesRegex(ValueError,'native environment'):q.audit(self.root,'aos')
        (self.root/'host.json').write_text(json.dumps(dict(machine='x86_64',ros='humble',ubuntu='22.04',mode='aos')))
        with self.assertRaisesRegex(ValueError,'native environment'):q.audit(self.root,'aos')

    def test_manifest_changed(self):
        (self.root/'summary.json').write_text('{}')
        (self.root/'runtime.sha256').write_text('incorrect')
        with self.assertRaisesRegex(ValueError,'wrong root runtime'):q.audit(self.root,'any')

    def test_online_flags(self):
        p=self.root/'online-1';(p/'map').mkdir(parents=True)
        for f in (p,self.root):shutil.copyfile(q.HERE/'runtime.sha256',f/'runtime.sha256')
        (p/'run.json').write_text(json.dumps(dict(case='online',cpus=[0],original_sha256=q.M20)))
        (p/'summary.json').write_text(json.dumps(dict(publisher=dict(saved=True,start_monotonic=0,duration=12,late_p99_ms=1,late_max_ms=3))))
        (p/'cpu.csv').write_text('monotonic_ns,cpu_s\n'+''.join(str(i*200000000)+','+str(.04*i)+'\n' for i in range(61)))
        with gzip.open(p/'details.gz','wt') as f:
            for t in ('11:00:00.000','11:00:00.200'):
                f.write('I1220 '+t+' 123 node.cc:5] Odometry sample 1\n')
        def synthetic(*_):
            return dict(revision=q.REV,review_flags='',run='online-1',raw_dz_m=0.1,gap_m=0.1,places_bin='a',global_pcd='b')
        with patch.object(q,'inspect',synthetic):
            for row,flag in [('1,0',False),('2,0',True),('1,1',True),('0,0',True)]:
                (p/'map/sensor_counts.csv').write_text('sensor,sampled_publishers_max,query_errors\nimu,1,0\nlidar,'+row+'\n')
                hit=q.audit(self.root,'any')
                self.assertEqual('publisher_count' in hit['rows'][0]['flags'],flag)
                self.assertEqual(hit['status'],'review' if flag else 'screen_only')

if __name__=='__main__':unittest.main(verbosity=2)
