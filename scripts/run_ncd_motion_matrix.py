"""Replay predeclared NCD motion comparisons in separate, immutable output directories."""
import argparse
from pathlib import Path

import ncd_motion_stage2 as motion
import ncd_motion_controls as controls
from score_ncd_stage2 import TIMED, FULL, extension_dir, paths_for, timed_out_rows, verified_run


def run(study, root, batch, cache):
    paths=paths_for(root)
    if batch=='controls':
        controls.run(paths['motion-weighted'],paths['controls'])
    elif batch=='challenge':
        motion.challenge(study,paths['challenge'])
    elif batch=='extend':
        for name,(prepared,mode,_) in FULL.items():
            if cache is not None and mode!=cache:continue
            _,rows,_=verified_run(paths[name])
            for offset in timed_out_rows(rows):
                motion.run_batch(paths[prepared],mode,extension_dir(root,mode,offset),600.,[offset])
    else:
        for name,(prepared,mode,offsets) in (TIMED if batch=='timed' else FULL).items():
            if cache is None or cache==mode:
                motion.run_batch(paths[prepared],mode,paths[name],30. if batch=='timed' else 240.,offsets)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch',choices=('timed','full','extend','controls','challenge'))
    parser.add_argument('--study',type=Path,required=True)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--cache',choices=('off','cold','warm'))
    args=parser.parse_args()
    run(args.study.resolve(),args.run.resolve(),args.batch,args.cache)
