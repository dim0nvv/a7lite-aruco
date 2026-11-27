"""Summarize a completed live run, including a confirmed marker-free interval."""
import argparse
from collections import Counter
import json
from pathlib import Path
import numpy as np


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path)
    p.add_argument('--negative-first',type=int,required=True)
    p.add_argument('--negative-count',default=1000,type=int)
    args = p.parse_args()
    run = args.run
    rows = [json.loads(s) for s in (run/'frames.jsonl').read_text().splitlines()]
    summary = json.loads((run/'summary.json').read_text())
    c = json.loads((run/'corners.json').read_text())
    negative = [r for r in rows if args.negative_first <= r['frame'] < args.negative_first+args.negative_count]
    if len(negative)!=args.negative_count:
        raise ValueError('negative interval incomplete')
    if not all(i==r['frame']==r['frame_id'] and r['session']==summary['session'] and r['completed']==i+1
               for i,r in enumerate(rows)):
        raise ValueError('sequence mismatch')
    if not all(a['source']<b['source'] for a,b in zip(rows,rows[1:])):
        raise ValueError('camera index repeated')
    lat = [1000*(r['received']-r['captured']) for r in rows]
    work = [r['processing_ms'] for r in rows]
    histogram = Counter(int(r['received']) for r in rows)
    seconds = [histogram[k] for k in range(int(rows[-1]['received']))]
    errors = [v for r in c['samples'] for v in r.get('opencv124_error',[])]
    result = dict(
        elapsed_s=summary['duration'], frame_count=len(rows), output_fps=summary['output_fps'],
        unique_input_fps=summary['distinct_fps'], fpga_fps=summary['board_fps'],
        delivery_fps=summary['camera_delivery_fps'], distinct_crcs=summary['distinct_crc'],
        integrity=summary['integrity'], throughput_pass=summary['passed'],
        full_second_min=min(seconds), full_seconds_below_40=sum(n<40 for n in seconds),
        capture_delivery_to_uart_ms_p50_p95_max=np.percentile(lat,[50,95,100]).tolist(),
        fpga_ms_p50_p95_max=np.percentile(work,[50,95,100]).tolist(),
        detector_status=dict(Counter(r['status'] for r in rows)),
        all_reported_ids=dict(Counter(m['id'] for r in rows for m in r['markers'])),
        negative_first=negative[0]['frame'], negative_last=negative[-1]['frame'],
        negative_count=len(negative), negative_with_detections=sum(bool(r['markers']) for r in negative),
        negative_sample_ids=[r['frame'] for r in negative if r['sample']],
        periodic_images=len(c['samples']), eligible_side30=c['side30'], manual_seeded=c['manual'],
        opencv124_common_corners=len(errors), opencv124_p95=float(np.percentile(errors,95)) if errors else None)
    (run/'acceptance.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
