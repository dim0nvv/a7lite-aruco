"""Independent edge-fit labels and OpenCV cross-checks on periodic live samples."""
import argparse
import json
import zlib
from pathlib import Path
import cv2
import numpy as np


def edge_corners(im, seeds):
    lines = []
    radius = max(7, round(im.shape[0]/40))
    offset = np.arange(-radius, radius+.1, .25)
    for a, b in zip(seeds, np.roll(seeds,-1,axis=0)):
        edge = b-a
        normal = np.array([-edge[1],edge[0]]) / np.linalg.norm(edge)
        center = a + np.linspace(.18,.82,43)[:,None]*edge
        coords = center[:,None,:] + offset[None,:,None]*normal
        profiles = cv2.remap(im.astype('float32'), coords[:,:,0].astype('float32'),
                             coords[:,:,1].astype('float32'), cv2.INTER_LINEAR)
        # Exterior is light, black border is on the right in image coordinates.
        smooth = cv2.GaussianBlur(profiles,(13,1),2.4)
        grad = smooth[:,:-4] - smooth[:,4:]
        pos = grad.argmax(axis=1)
        strength = grad[np.arange(len(pos)),pos]
        valid = (pos>2) & (pos<grad.shape[1]-3) & (strength>2)
        if valid.sum() < 25:
            raise ValueError('insufficient edge contrast')
        points = center[valid] + offset[pos[valid]+2,None]*normal
        vx,vy,x,y = cv2.fitLine(points.astype('float32'),cv2.DIST_HUBER,0,.01,.01).ravel()
        lines.append(np.array([-vy,vx,vy*x-vx*y]))
    corners = []
    for i in range(4):
        p = np.cross(lines[i-1],lines[i])
        corners.append(p[:2]/p[2])
    return np.asarray(corners)


def ordered(im, corners, dictionary):
    ideal = cv2.aruco.generateImageMarker(dictionary,7,60)[5::10,5::10]>0
    target = np.array([[-.5,-.5],[59.5,-.5],[59.5,59.5],[-.5,59.5]],np.float32)
    scores = []
    for rot in range(4):
        q = np.roll(corners,-rot,axis=0).astype('float32')
        warp = cv2.warpPerspective(im,cv2.getPerspectiveTransform(q,target),(60,60))
        values = np.median(warp.reshape(6,10,6,10)[:,3:7,:,3:7],axis=(1,3))
        threshold = (np.median(values[ideal])+np.median(values[~ideal]))/2
        scores.append(int(np.sum((values>threshold)!=ideal)))
    if min(scores)>1 or scores.count(min(scores))!=1:
        raise ValueError('ID7 orientation ambiguous')
    return np.roll(corners,-np.argmin(scores),axis=0)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path)
    ap.add_argument('--seeds',type=Path,help='Blinded clockwise clicks on a 240px preview')
    args = ap.parse_args()
    rows = {r['frame']:r for r in map(json.loads,(args.run/'frames.jsonl').read_text().splitlines())}
    manual = json.loads(args.seeds.read_text()) if args.seeds else {}
    settings = args.run/'settings.json'
    gain = json.loads(settings.read_text())['gain'] if settings.exists() else 1
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(dictionary,params)
    samples = []
    for file in sorted(args.run.glob('[0-9]*.png')):
        fid = int(file.stem)
        im = cv2.imread(str(file),0)
        r = rows[fid]
        low = cv2.convertScaleAbs(cv2.resize(im,(124,124),interpolation=cv2.INTER_AREA),alpha=gain)
        if zlib.crc32(low.tobytes()) != r['frame_crc']:
            raise ValueError('wrong source image')
        def detect(img):
            corners,ids,_ = detector.detectMarkers(img)
            return {} if ids is None else {int(mid):q.reshape(4,2) for mid,q in zip(ids.ravel(),corners)}
        native = cv2.normalize(im,None,0,255,cv2.NORM_MINMAX)
        hi,lo = detect(native),detect(low)
        board = {m['id']:np.array(m['corners']) for m in r['markers']}
        row = dict(frame=fid,fpga=list(board),opencv124=list(lo),opencv_native=list(hi))
        if 7 in lo and 7 in board:
            row['opencv124_error'] = np.linalg.norm(lo[7]-board[7],axis=1).tolist()
        hand = str(fid) in manual
        seed = hi.get(7)
        if hand:
            seed = (np.array(manual[str(fid)])+.5)*im.shape[0]/240-.5
        elif seed is None:
            # A fixed threshold window samples a different physical area at
            # half resolution. Refit every candidate on the original image.
            half = cv2.resize(native,None,fx=.5,fy=.5,interpolation=cv2.INTER_AREA)
            candidate = detect(half).get(7)
            if candidate is not None:
                seed = (candidate+.5)*im.shape[0]/half.shape[0]-.5
                row['reference_seed_scale'] = .5
        if seed is not None:
            try:
                q = ordered(native,edge_corners(native,seed),dictionary)
            except ValueError as exc:
                row['label_error'] = str(exc)
            else:
                q = (q+.5)*124/im.shape[0]-.5
                row.update(reference=q.tolist(), hand_seeded=hand,
                           min_side=float(np.linalg.norm(q-np.roll(q,1,axis=0),axis=1).min()))
                if 7 in board:
                    row['error'] = np.linalg.norm(q-board[7],axis=1).tolist()
        samples.append(row)
    def stats(group):
        errors = [v for r in group for v in r.get('error',[])]
        return dict(labeled=len(group),found=sum('error' in r for r in group),
                    corners=len(errors),median=float(np.median(errors)) if errors else None,
                    p95=float(np.percentile(errors,95)) if errors else None,
                    max=max(errors,default=None))
    out = dict(samples=samples,all_labeled=stats([r for r in samples if 'reference' in r]),
               side30=stats([r for r in samples if r.get('min_side',0)>=30]),
               manual=stats([r for r in samples if r.get('hand_seeded')]))
    (args.run/'corners.json').write_text(json.dumps(out,indent=2))
    print(json.dumps({k:v for k,v in out.items() if k!='samples'}))


if __name__ == '__main__':
    main()
