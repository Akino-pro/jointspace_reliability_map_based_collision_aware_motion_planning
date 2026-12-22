import csv,json,hashlib,statistics
from pathlib import Path
from collections import Counter
import os,sys
root=Path(os.environ.get("EQUAL7R_OUTPUT",Path(__file__).parent))
def read(f):return json.loads((root/f).read_text())
data=read('recovery.json')
for file,expected in data['sources'].items():
    assert hashlib.sha256((root/file).read_bytes()).hexdigest()==expected
methods=read('nominal.json')['methods']
summary={}
for name,m in methods.items():
    trials=[v for v in data['rows'] if v['method']==name]
    print(name,len(trials),sum(v['success'] for v in trials))
    if not m['success']:
        assert not trials
        summary[name]=dict(status=m['status'])
        continue
    assert len(trials)==70 and {(v['index'],v['joint']) for v in trials}=={(k,j) for k in range(1,11) for j in range(1,8)}
    successes=[v for v in trials if v['success']]
    summary[name]=dict(query_s=m['query_s'],nominal_rad=m['length'],success=len(successes),locks=len(trials),
        successful_recovery_rad=statistics.mean(v['length'] for v in successes) if successes else None,
        response_median_ms=statistics.median(v['seconds'] for v in trials)*1000,
        status=Counter(v['status'] for v in trials),
        prediction_matches=sum(v['predicted']==v['success'] for v in trials),
        false_positive=sum(v['predicted'] and not v['success'] for v in trials),
        false_negative=sum(not v['predicted'] and v['success'] for v in trials))
if '--shared-memory' not in sys.argv and (root/'memory.csv').exists():
    mem=list(csv.reader((root/'memory.csv').open()))
    summary['sampled_peak_MiB']=max(int(x[2]) for x in mem)/2**20
    summary['minimum_available_GiB']=min(int(x[1]) for x in mem)/2**20
(root/'summary.json').write_text(json.dumps(summary,indent=2))
