"""Exercise the actual offline error writer with an embedded multi-line diagnostic."""
from pathlib import Path
import tempfile, subprocess, yaml
exe = Path('devel/lib/yh_livo/offline_mapping')
with tempfile.TemporaryDirectory() as tmp:
    group = Path(tmp)
    # A missing bag raises a filesystem error including the missing path.
    name = str(group / 'input "x"\\missing\n  multi-line\n\n   indented\tcolumn')
    import json
    Path(name).write_text(json.dumps(dict(stop_ns=123,calibration_id="test",sha256={},
                             bag=name+'-missing',sensor='',camera='',mask='',trajectory='',observations='')))
    result = subprocess.run([str(exe), '--manifest', name, '--output', str(group/'mapping')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    assert result.returncode==1 and not (group/'mapping').exists()
    [failure] = list(group.glob('mapping.failure.*'))
    record = yaml.safe_load(failure.read_text())
    assert record['complete'] is False
    assert result.stderr.startswith('offline_mapping failed: ') and name in result.stderr,repr(result.stderr)
    assert record['manifest']==name, repr(record['manifest'])
    assert result.stderr=='offline_mapping failed: '+record['error']+'\n', repr(record['error'])
    print('PASS: failed solver exit 1, exact manifest and multiline error, no completed map')
