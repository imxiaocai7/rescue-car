"""Shared RGB fence candidates with optional depth height filtering."""

import cv2
import numpy as np


def detect_wall_tops(image, min_support=.48, *, metric=False):
    """Find long light-wall boundaries with a darker scene above the wall."""
    height, width = image.shape[:2]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 1.0)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    upper = cv2.Canny(blurred, 36, 94)
    upper[:3] = 0
    upper[round(height*.95):] = 0
    lines = cv2.HoughLinesP(upper, 1, np.pi/720, max(22, width//16),
                            minLineLength=max(60, width//10), maxLineGap=max(8, width//32))
    if lines is None:
        return []
    candidates = []
    t = np.linspace(.06, .94, 32)
    for x0, y0, x1, y1 in lines.reshape(-1, 4):
        if x0 > x1:
            x0, y0, x1, y1 = x1, y1, x0, y0
        start, end = np.array([x0,y0]), np.array([x1,y1])
        axis = end-start
        length = np.linalg.norm(axis)
        if axis[0] < .38*length or (y0+y1)/2 > height*.90:
            continue
        normal = np.array([-axis[1],axis[0]]) / length
        points = start + t[:,None]*axis

        # This is the upper border of the white vertical wall, so normal
        # samples immediately below it should look like wall material.
        distances = np.array([-7.,-4.,3.,6.,9.])
        pixels = np.rint(points[:,None,:] + distances[None,:,None]*normal).astype(int)
        visible = ((pixels >= [0,0]) & (pixels < [width,height])).all(axis=(1,2))
        if np.count_nonzero(visible) < 18:
            continue
        x, y = pixels[visible].transpose(2,0,1)
        intensity = gray[y,x].astype(np.float32)
        saturation = hsv[y,x,1]
        hue = hsv[y,x,0]
        # Purple safety-zone trim next to pale floor otherwise looks like
        # a dark-to-light wall edge. Its color is persistent along the line.
        inner_trim = (saturation[:,:2] > 95) & (hue[:,:2] >= 92) & (hue[:,:2] <= 168)
        if float(inner_trim.mean()) > .24:
            continue
        wall = ((saturation[:,2:] < 80) & (intensity[:,2:] > 100)).mean(axis=1)
        contrast = np.median(intensity[:,2:],axis=1) - np.mean(intensity[:,:2],axis=1)
        support = float(np.mean((wall >= 2/3) & (contrast >= 17)))
        white = float(np.mean(wall >= 2/3))
        if support < min_support or white < .68:
            continue
        midpoint = (start+end)/2
        # Prefer long exterior candidates. Short features well below the
        # horizon are commonly ramps, safety-zone rims or floor markings.
        if not metric and midpoint[1] > height*.31 and length < width*.25:
            continue
        if not metric and length < width*.16 and height*.22 < midpoint[1] and width*.27 < midpoint[0] < width*.73:
            continue
        score = support * .53 + white * .17 + .23 * min(length/(width*.72),1)
        score += .07 * (1 - midpoint[1]/height)
        candidates.append((score,start,end,axis/length,support))
    accepted = []
    for score, start, end, direction, support in sorted(candidates,key=lambda item:item[0],reverse=True):
        normal = np.array([-direction[1],direction[0]])
        center = (start+end)/2
        length = np.linalg.norm(end-start)
        if not metric and length < width*.165:
            joins_corner = any(
                abs(prev @ direction) < .997 and
                min(np.linalg.norm(p-q) for p in (a,b) for q in (start,end)) < width*.043
                for _, a, b, prev, _ in accepted
            )
            if not joins_corner:
                continue
        duplicate = False
        for _, a, b, prev, _ in accepted:
            delta = (a+b)/2-center
            a_along, b_along = sorted((float(direction @ (a-center)), float(direction @ (b-center))))
            overlap = min(length/2,b_along) - max(-length/2,a_along)
            shares_span = overlap > .24 * min(length,np.linalg.norm(b-a))
            separation = 5 if metric else height*.16
            if abs(prev @ direction) > .986 and shares_span and abs(normal @ delta) < separation:
                duplicate = True
                break
        if duplicate:
            continue
        accepted.append((score,start,end,direction,support))
        if len(accepted) == (12 if metric else 3):
            break
    return [{"pixels":[start.tolist(),end.tolist()],"support":round(support,3)}
            for _,start,end,_,support in accepted]


def bottom_options(gray, edge_lines, upper):
    """Rank observed lower edges under a white-wall upper edge."""
    top = np.asarray(upper,dtype=float)
    h, w = gray.shape
    scores=[]
    for cand in edge_lines:
        low = np.array(sorted(map(tuple,cand)),dtype=float)
        start,end=max(top[0,0],low[0,0]),min(top[1,0],low[1,0])
        if end-start < max(36,.35*(top[1,0]-top[0,0])):
            continue
        u=np.linspace(start,end,28)
        top_y=np.interp(u,top[:,0],top[:,1])
        bottom_y=np.interp(u,low[:,0],low[:,1])
        gap=bottom_y-top_y
        if np.min(gap)<4 or gap.max()>h*.28 or (gap.max()-gap.min())>max(14,.9*np.median(gap)):
            continue
        x=np.rint(u).astype(int)
        y=np.rint(bottom_y).astype(int)
        if (y<3).any() or (y>=h-3).any() or (x<0).any() or (x>=w).any():
            continue
        wall=gray[y-3,x].astype(float)
        step=np.abs(gray[y+2,x].astype(float)-wall)
        support=np.mean((step>=6)&(wall>93))
        if support<.38:
            continue
        top_clip=np.column_stack(([start,end], np.interp([start,end],top[:,0],top[:,1])))
        bot_clip=np.column_stack(([start,end], np.interp([start,end],low[:,0],low[:,1])))
        score=float(support)+.35*(end-start)/(top[1,0]-top[0,0])
        scores.append((score,top_clip,bot_clip))
    return sorted(scores,key=lambda item:item[0],reverse=True)[:5]


def detect_wall_edges(image, min_support, geometry=None, *, require_height=False,
                      fence_height_m=.015, tolerance_m=.015):
    if require_height and geometry is None:
        return []
    tops=detect_wall_tops(image,min_support,metric=geometry is not None)
    if not tops:
        return []
    gray=cv2.GaussianBlur(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),(3,3),.7)
    low=cv2.Canny(gray,14,48)
    lines=cv2.HoughLinesP(low,1,np.pi/360,20,minLineLength=36,maxLineGap=19)
    searchable=[] if lines is None else lines.reshape(-1,2,2)
    results=[]
    for top in tops:
        for _,upper,bottom in bottom_options(gray,searchable,top["pixels"]):
            verified = (geometry.check_pair(upper,bottom,fence_height_m=fence_height_m,tolerance_m=tolerance_m)
                        if geometry is not None else {"height_verified":False})
            if verified is None:
                continue
            if any(abs(np.mean(item["pixels"],axis=0)[1]-upper.mean(axis=0)[1])<5 and
                   max(item["pixels"][0][0],upper[0,0])<min(item["pixels"][1][0],upper[1,0])
                   for item in results):
                break
            results.append(dict(pixels=np.rint(upper).astype(int).tolist(),
                                bottom_pixels=np.rint(bottom).astype(int).tolist(),
                                support=top["support"],**verified))
            break
        else:
            if geometry is None:
                results.append({**top,"bottom_pixels":None,"height_verified":False})
        if len(results)>=3:
            break
    return results


def overlay_candidates(image, candidates):
    """Draw candidates in the original image coordinates."""
    for edge in candidates:
        verified = edge.get("height_verified", False)
        for key, color in (("pixels", (65, 228, 255)), ("bottom_pixels", (255, 200, 90))):
            if edge.get(key) is None:
                continue
            a, b = map(tuple, edge[key])
            cv2.line(image, a, b, (20, 20, 20), 5, cv2.LINE_AA)
            cv2.line(image, a, b, (65, 240, 75) if verified else color, 2, cv2.LINE_AA)
    verified = bool(candidates) and all(edge.get("height_verified") for edge in candidates)
    label = "FIELD: RGB-D VERIFIED" if verified else "FIELD: RGB CANDIDATES - DEPTH UNVERIFIED"
    if not candidates:
        label = "FIELD: NO CANDIDATES"
    position = (8, image.shape[0] - 9)
    cv2.putText(image, label, position, cv2.FONT_HERSHEY_SIMPLEX, .43, (20, 20, 20), 3, cv2.LINE_AA)
    cv2.putText(image, label, position, cv2.FONT_HERSHEY_SIMPLEX, .43, (230, 240, 255), 1, cv2.LINE_AA)
    return image
