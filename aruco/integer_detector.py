"""Integer model of the ArUco RTL.

v3 retries a rejected bilinear sample once with projective cell centers.
Both reads use the same candidate, decoder, Otsu threshold rule and dictionary.
OpenCV enumerates the connected components; RTL implements that step with a queue.
"""
import itertools,json
from pathlib import Path
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
QUADS=list(itertools.combinations(range(8),4))
D=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
def word(bits):
    v=0
    for b in bits.flat:v=(v<<1)|int(b)
    return v
CODES=[word(np.rot90(cv2.aruco.generateImageMarker(D,i,6)[1:5,1:5]>0,-r)) for i in range(50) for r in range(4)]
assert len(set(CODES))==200
CODE_INDEX = {code: index for index, code in enumerate(CODES)}
GRID_Y, GRID_X = np.mgrid[1:12:2, 1:12:2]
U = GRID_X.reshape(-1, 1)
V = GRID_Y.reshape(-1, 1)

def otsu(cells):
    values=sorted(cells);total=sum(values);prefix=0;best_num=-1;best_den=1;threshold=values[0]
    for k in range(35):
        prefix+=values[k];n=k+1
        if values[k]==values[k+1]:continue
        numerator=(total*n-prefix*36)**2;denominator=n*(36-n)
        if numerator*best_den>best_num*denominator:
            best_num=numerator;best_den=denominator;threshold=values[k]
    return threshold

def bilinear_centers(quad):
    q0, q1, q2, q3 = quad
    return ((12-U)*(12-V)*q0 + U*(12-V)*q1 + U*V*q2 + (12-U)*V*q3 + 72) // 144


def projective_centers(quad):
    """36 raster-ordered centers as exact, rounded image coordinates, or None."""
    q = np.asarray(quad, dtype=np.int64)
    edges = np.roll(q, -1, axis=0) - q
    next_edges = np.roll(edges, -1, axis=0)
    turns = edges[:, 0] * next_edges[:, 1] - edges[:, 1] * next_edges[:, 0]
    if not (np.all(turns > 0) or np.all(turns < 0)):
        return None

    # Weight at corner i is twice the area of the triangle opposite it.
    # The four homogeneous corners then obey H0 + H2 = H1 + H3.
    weights = np.roll(np.abs(turns), -1)
    weighted = q * weights[:, None]
    denominator = (12-U-V)*weights[0] + U*weights[1] + V*weights[3]
    numerator = (12-U-V)*weighted[0] + U*weighted[1] + V*weighted[3]
    return (numerator + denominator // 2) // denominator


def read_cells(image, centers, threshold_mode):
    cells = image[centers[:, 1], centers[:, 0]].tolist()
    attempt = dict(cells=cells, stage="contrast")
    low, high = min(cells), max(cells)
    if high - low < 32:
        return attempt

    threshold = otsu(cells) if threshold_mode == "otsu" else (high + low) // 2
    bits = np.asarray(cells).reshape(6, 6) > threshold
    border_bad = int(bits[0].sum() + bits[-1].sum() + bits[1:-1, 0].sum() + bits[1:-1, -1].sum())
    code = word(bits[1:5, 1:5])
    attempt.update(threshold=threshold, stage="border", border_bad=border_bad, word=code)
    if not border_bad:
        attempt["stage"] = "accepted" if code in CODE_INDEX else "code"
        attempt["nearest_hamming"] = min((code ^ c).bit_count() for c in CODES)
    return attempt


def detect_v2(image, *, trace=None, threshold_mode="otsu"):
    """Reproduce the pre-retry model on historical recordings."""
    return detect(image, trace=trace, threshold_mode=threshold_mode, projective_retry=False)


def detect(image, *, trace=None, threshold_mode="otsu", projective_retry=True):
    if threshold_mode not in ("otsu", "midpoint"):raise ValueError("Unknown threshold mode")
    image=np.asarray(image,dtype=np.uint8)
    ii=np.pad(image.astype(np.int64).cumsum(0).cumsum(1),((1,0),(1,0)))
    yy,xx=np.indices((124,124));l=np.maximum(xx-7,0);r=np.minimum(xx+8,124)
    t=np.maximum(yy-7,0);b=np.minimum(yy+8,124);area=(r-l)*(b-t)
    total=ii[b,r]-ii[t,r]-ii[b,l]+ii[t,l]
    binary=((image.astype(np.int64)+7)*area<total).astype(np.uint8)
    _,labels,stats,_=cv2.connectedComponentsWithStats(binary,8)
    results=[];status=0;tested=0
    components=sorted((np.flatnonzero(labels.flat==i) for i in range(1,len(stats))),key=lambda a:int(a[0]))
    for indices in components:
        if len(indices)<24:continue
        y,x=np.divmod(indices,124)
        if x.min()==0 or y.min()==0 or x.max()==123 or y.max()==123 or x.max()-x.min()<11 or y.max()-y.min()<11:continue
        if tested==32:status|=1;break
        tested+=1
        scores=[-(x+y),-y,x-y,x,x+y,y,y-x,-x]
        points=np.array([(int(x[np.argmax(s)]),int(y[np.argmax(s)])) for s in scores])
        best_area=0;best=None
        for combo in QUADS:
            q=points[list(combo)]
            a=int(sum(q[k,0]*q[(k+1)%4,1]-q[k,1]*q[(k+1)%4,0] for k in range(4)))
            if a>best_area:best_area=a;best=q
        info={"quad":best.tolist() if best is not None else None,"area":best_area,"pixels":len(indices),"stage":"area"}
        if trace is not None:trace.append(info)
        if best_area<160:continue
        q = best
        attempt = read_cells(image, bilinear_centers(q), threshold_mode)
        if projective_retry and attempt["stage"] != "accepted":
            info["bilinear"] = attempt
            centers = projective_centers(q)
            if centers is None:
                info["projective"] = {"stage": "geometry"}
            else:
                attempt = read_cells(image, centers, threshold_mode)
                info["projective"] = attempt
        info.update(attempt)
        if attempt["stage"] != "accepted":
            continue
        index = CODE_INDEX[attempt["word"]]
        rot = index % 4
        corners=[q[(k+rot)%4].tolist() for k in range(4)]
        # Nested components can decode a duplicate: keep first spatially identical marker.
        if any(m['id']==index//4 and sum(abs(np.array(m['corners']).mean(0)-np.array(corners).mean(0)))<4 for m in results):continue
        if len(results)==8:status|=2;break
        results.append({'id':index//4,'corners':corners})
    return {'markers':results,'status':status,'candidates':tested}

def detect_v4(image):
    result = detect(image)
    for marker in result['markers']:
        q = np.asarray(marker['corners'])
        marker['corners'] = (q + .5*np.sign(q-np.roll(q, 2, axis=0))).tolist()
    return result


def export(version="v2"):
    """Export a separate set of vectors for each detector revision."""
    if version not in ("v2", "v3", "v4"):
        raise ValueError("Unknown detector version")
    out=ROOT/'aruco/rtl-model';out.mkdir(exist_ok=True)
    (out/'dictionary.hex').write_text('\n'.join(f'{x:04x}' for x in CODES)+'\n')
    (out/'quads.hex').write_text('\n'.join(f'{(a<<9)|(b<<6)|(c<<3)|d:03x}' for a,b,c,d in QUADS)+'\n')
    records=json.loads((ROOT/'reports/aruco-reference/manifest.json').read_text())
    results=[];hit=miss=false=0;errors=[]
    for rec in records:
        image=cv2.imread(str(ROOT/'reports/aruco-reference'/rec['image']),0)
        result=detect_v4(image) if version=="v4" else detect(image,projective_retry=version=="v3")
        expected={m['id']:m for m in rec['expected']}
        found={m['id']:m for m in result['markers']}
        hit+=len(expected.keys()&found.keys());miss+=len(expected.keys()-found.keys());false+=len(found.keys()-expected.keys())
        for i in expected.keys()&found.keys():errors.extend(np.linalg.norm(np.array(expected[i]['corners'])-found[i]['corners'],axis=1).tolist())
        results.append({'name':rec['name'],'image':rec['image'],**result})
    summary={'frames':len(records),'correct_ids':hit,'missed_ids':miss,'unexpected_ids':false,
             'corner_mean_px':float(np.mean(errors)),'corner_max_px':max(errors)}
    suffix = "" if version=="v2" else "_"+version
    (out/f'vectors{suffix}.json').write_text(json.dumps(results,indent=2))
    (out/f'quality{suffix}.json').write_text(json.dumps(summary,indent=2));print(summary)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description="Export ArUco ROMs and detector reference vectors.")
    parser.add_argument("--version", choices=("v2", "v3", "v4"), default="v2")
    export(parser.parse_args().version)
