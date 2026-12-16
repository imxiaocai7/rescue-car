"""Projected centres of the two bays of a 600 x 300 mm zone."""
import json
from pathlib import Path
from functools import lru_cache
import numpy as np
import cv2


@lru_cache(maxsize=4)
def inverse_camera(w, h):
    c = json.loads(Path(__file__).with_name("task_depth_calibration.json").read_text())["rgb"]
    sx, sy = w/c["width"], h/c["height"]
    return np.linalg.inv([[sx*c["fx"], 0, sx*c["cx"]],
                          [0, sy*c["fy"], sy*c["cy"]], [0, 0, 1]])


def edge_vertices(q,w,h):
    return np.count_nonzero(((q < 1) | (q >= [w-2,h-2])).any(axis=1))


def divider_visible(image, poly, name):
    # Check a dark divider between two coloured samples on several scan lines.
    q = np.asarray(poly,np.int32)
    x,y,w,h = cv2.boundingRect(q)
    if w < 60 or h < 16:
        return False
    mask = np.zeros((h,w),np.uint8)
    cv2.fillConvexPoly(mask,q-np.int32([x,y]),1)
    hits = 0
    channel = 2 if name == "red_zone" else 0
    for row in np.linspace(int(.3*h),int(.7*h),9).astype(int):
        cols = np.flatnonzero(mask[row])
        if len(cols)<40:
            continue
        line = image[y+row,x+cols,channel].astype(float)
        n = len(line)
        sides = min(np.median(line[n//5:n//3]),np.median(line[2*n//3:4*n//5]))
        mid = line[int(.40*n):int(.60*n)]
        width = max(2,n//65)
        if np.convolve(mid,np.ones(width)/width,'valid').min() < sides*.72:
            hits += 1
    return hits >= 5


def zone_centres(polygon, w, h):
    q = np.asarray(polygon, np.float32)
    if q.shape != (4, 2) or not np.isfinite(q).all():
        return None
    if (q < 0).any() or (q >= [w,h]).any():
        return None
    if edge_vertices(q,w,h) > 1:
        return None
    q = cv2.convexHull(q).reshape(-1, 2)
    if len(q) != 4 or cv2.contourArea(q) < 48:
        return None
    H = cv2.getPerspectiveTransform(np.float32([[0,0],[1,0],[1,1],[0,1]]), q)
    # Remove perspective foreshortening before deciding which axis spans both bays.
    a, b = np.linalg.norm((inverse_camera(w,h) @ H)[:, :2], axis=0)
    if min(a,b) <= 0 or not 1.15 < max(a,b)/min(a,b) < 4:
        return None
    uv = np.float32([[.25,.5],[.75,.5],[.5,0],[.5,1]])
    if b > a:
        uv = uv[:, ::-1].copy()
    p = cv2.perspectiveTransform(uv[None], H)[0]
    if abs(p[0,0]-p[1,0]) < 4:
        return None
    if p[0,0] > p[1,0]:
        p[[0,1]] = p[[1,0]]
    return p


def verified_zones(image, geometry):
    """Sample the same unannotated frame as the polygons. Exclude purple rims."""
    h,w = image.shape[:2]
    result = {}
    for name in ("red_zone", "blue_zone"):
        p = zone_centres(geometry.get(name, []), w, h)
        if p is None:
            continue
        q = np.asarray(geometry[name])
        if edge_vertices(q,w,h) and not divider_visible(image,q,name):
            continue
        for x,y in np.rint(p[:2]).astype(int):
            b,g,r = np.median(image[max(0,y-2):y+3,max(0,x-2):x+3], axis=(0,1))
            if name == "red_zone":
                if r < 70 or r-max(b,g) < 25:
                    break
            elif b < 90 or b-r < 40 or g-r < 10 or b-g < 8:
                break
        else:
            result[name] = p.tolist()
    return result


def draw_zones(image, geometry, verified):
    h,w = image.shape[:2]
    for name, color in (("red_zone",(65,60,255)), ("blue_zone",(255,155,70))):
        poly = geometry.get(name)
        if not poly:
            continue
        p = verified.get(name)
        if p is None:
            continue
        left,right,start,end = [tuple(pt) for pt in np.rint(p).astype(int)]
        cv2.polylines(image,[np.int32(poly)],True,color,2)
        cv2.line(image,start,end,(255,255,255),1)
        for pt,label,tint in ((left,"L",(80,255,100)),(right,"R",(0,175,255))):
            cv2.circle(image,pt,4,(0,0,0),-1)
            cv2.circle(image,pt,3,tint,-1)
            for ink,size in (((0,0,0),3),(tint,1)):
                cv2.putText(image,label,(pt[0]-4,pt[1]-6),0,.45,ink,size,cv2.LINE_AA)
