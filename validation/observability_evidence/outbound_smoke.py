"""Fresh sensor-only isolation check, separate from the registered cold starts."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'hawkins_v2'))
import run_comparison as test
run=test.new_run(sys.argv[1])
manifest=test.freeze(run,mapping_only=True)
for group in sys.argv[2:] or ['B']:
    test.mapping(test.new_run(run/group),manifest)
    print(test.read(run/group/'mapping/backend_summary.json'))
    print((run/group/'mapping/raw_trajectory.tum').read_text().splitlines()[-1])
    if group=='B':
        print(test.offline_manifest(run)['sha256'])
        test.save(run/'manifest.json',test.offline_manifest(run))
