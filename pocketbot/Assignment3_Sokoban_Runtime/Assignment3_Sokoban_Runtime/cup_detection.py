"""Color-independent cap proposals on the rectified Sokoban playing field.

All sizes are fractions of the distance between adjacent junctions. The
detector proposes at most one cap per junction; the operator must review it.
"""
import math

import cv2 as cv
import numpy as np

from recognition import PITCH

CUP_MODES = ("Auto", "Shape Only", "Specific Color")
MODE_KEYS = {"Auto": "auto", "Shape Only": "shape", "Specific Color": "color"}


def cup_mode(config):
    # Old JSON with an explicit color list retains its legacy behavior. New
    # source-picker sessions without such a list default to color-free Auto.
    value = config.get("cap_detection", "color" if config.get("cap_colors") else "auto")
    if value not in MODE_KEYS.values():
        raise ValueError("cap_detection must be auto, shape or color")
    return value


def _ring_support(channels, ellipse, minimum_contrast):
    """Require aligned radial gradients around a curved rim (not square blocks)."""
    x, y, a, b, angle = ellipse
    phase = np.linspace(0, 2*np.pi, 64, endpoint=False, dtype=np.float32)
    c, s = math.cos(angle), math.sin(angle)
    dx = a*np.cos(phase)*c - b*np.sin(phase)*s
    dy = a*np.cos(phase)*s + b*np.sin(phase)*c
    nx = np.cos(phase)*c/a - np.sin(phase)*s/b
    ny = np.cos(phase)*s/a + np.sin(phase)*c/b
    norm = np.hypot(nx,ny)
    nx,ny = nx/norm,ny/norm
    radial = np.linspace(.88,1.12,7,dtype=np.float32)[:,None]
    px = (x+radial*dx).astype(np.float32)
    py = (y+radial*dy).astype(np.float32)
    evidence = np.zeros(64,dtype=bool)
    for gx,gy in channels:
        sx = cv.remap(gx,px,py,cv.INTER_LINEAR,borderMode=cv.BORDER_REPLICATE)
        sy = cv.remap(gy,px,py,cv.INTER_LINEAR,borderMode=cv.BORDER_REPLICATE)
        magnitude = np.hypot(sx,sy)
        alignment = np.abs(sx*nx+sy*ny)/(magnitude+1e-6)
        evidence |= np.any((magnitude>=minimum_contrast*.22) & (alignment>=.94),axis=0)
    sectors = evidence.reshape(8,8).sum(axis=1)
    if evidence.mean()<.55 or np.count_nonzero(sectors>=3)<7:
        return 0.
    return float(evidence.mean())


def _disk_fill(channels, ellipse):
    """Reject grid squares/crosses and arbitrary edges by testing a filled disk."""
    x,y,a,b,angle = ellipse
    radius = int(math.ceil(1.55*max(a,b)))
    left, right = max(0,int(x)-radius), min(channels[0].shape[1],int(x)+radius+1)
    top,bottom = max(0,int(y)-radius), min(channels[0].shape[0],int(y)+radius+1)
    yy,xx = np.mgrid[top:bottom,left:right]
    c,s = math.cos(angle),math.sin(angle)
    u = ((xx-x)*c+(yy-y)*s)/a
    v = (-(xx-x)*s+(yy-y)*c)/b
    rr = np.hypot(u,v)
    diagonal = (np.abs(xx-x)>.36*min(a,b)) & (np.abs(yy-y)>.36*min(a,b))
    inner = rr<.6
    outside = (rr>=1.19)&(rr<=1.48)&diagonal
    region = (rr<=1.48) & ((rr<=1.)|diagonal)
    disk = rr<=1.
    if not np.any(inner) or not np.any(outside):
        return 0.
    best = 0.
    for ch in channels:
        patch = ch[top:bottom,left:right]
        mid, bg = float(np.median(patch[inner])),float(np.median(patch[outside]))
        if abs(mid-bg)<15:
            continue
        for ratio in (.35,.5,.65):
            threshold = mid+(bg-mid)*ratio
            mask = patch<threshold if mid<bg else patch>threshold
            intersection = np.count_nonzero(mask & disk & region)
            union = np.count_nonzero((mask|disk)&region)
            if union:
                best=max(best,intersection/union)
    return best


def shape_centers(rectified, vision, excluded=(), use_color=True):
    """Combine circle/ellipse proposals and ring verification, independent of hue."""
    cfg = vision.config
    lo = float(cfg.get("cap_min_diameter", .22))
    hi = float(cfg.get("cap_max_diameter", .65))
    if not .1 <= lo < hi <= .9:
        raise ValueError("cap diameters must satisfy 0.1 <= min < max <= 0.9 (grid pitch units)")
    minimum_contrast = float(cfg.get("cap_edge_contrast", 16))
    if not 5 <= minimum_contrast <= 80:
        raise ValueError("cap_edge_contrast must be between 5 and 80")
    rmin, rmax = round(lo*PITCH/2), round(hi*PITCH/2)
    gray = cv.cvtColor(rectified, cv.COLOR_BGR2GRAY)
    channels = [cv.GaussianBlur(gray, (5,5), .9)]
    if use_color:
        sat = cv.cvtColor(rectified, cv.COLOR_BGR2HSV)[:,:,1]
        channels.append(cv.GaussianBlur(sat, (5,5), .9))
    gradients = [(cv.Sobel(ch,cv.CV_32F,1,0,ksize=3,scale=1/8),
                  cv.Sobel(ch,cv.CV_32F,0,1,ksize=3,scale=1/8)) for ch in channels]
    proposals = []
    chromatic = []
    for ch in channels:
        circles = cv.HoughCircles(ch, cv.HOUGH_GRADIENT, dp=1.1,
                                  minDist=.4*PITCH, param1=75, param2=17,
                                  minRadius=rmin, maxRadius=rmax)
        if circles is not None:
            proposals.extend((float(x),float(y),float(r),float(r),0.) for x,y,r in circles[0])
        edges = cv.Canny(ch, 35, 80)
        # Both the edge contours and (in Auto) compact saturated regions propose
        # ellipse fits. They must pass the same radial-evidence check.
        masks = [edges]
        if use_color and ch is channels[-1]:
            for level in (55,85,115):
                mask = cv.inRange(ch, level, 255)
                masks.append(cv.morphologyEx(mask, cv.MORPH_CLOSE, np.ones((3,3),np.uint8)))
        for mask in masks:
            contours, _ = cv.findContours(mask, cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                if len(cnt)<5:
                    continue
                area = cv.contourArea(cnt)
                perimeter = cv.arcLength(cnt,True)
                if area < .5*math.pi*rmin*rmin or perimeter <= 0:
                    continue
                if 4*math.pi*area/(perimeter*perimeter) < .64:
                    continue
                (x,y),(w,h),angle = cv.fitEllipse(cnt)
                a,b = w/2,h/2
                if not rmin <= min(a,b) <= max(a,b) <= rmax or min(a,b)/max(a,b)<.68:
                    continue
                if not .62 <= area/(math.pi*a*b) <= 1.28:
                    continue
                ellipse = (x,y,a,b,math.radians(angle))
                proposals.append(ellipse)
                if mask is not edges and 4*math.pi*area/(perimeter*perimeter)>=.79 and .85<=area/(math.pi*a*b)<=1.12:
                    chromatic.append(ellipse)
    occupied = set(map(tuple, excluded))
    ranked = []
    chromatic = set(chromatic)
    for ellipse in proposals:
        center = np.asarray(ellipse[:2])
        grid = vision.grid_position(center)
        if not (-.38<=grid[0]<=vision.cols-.62 and -.38<=grid[1]<=vision.rows-.62):
            continue
        pos = vision.cell(center)
        if pos is not None and tuple(pos) in occupied:
            continue
        if any(np.linalg.norm(grid-np.asarray(p))<.48 for p in occupied):
            continue
        score = _ring_support(gradients,ellipse,minimum_contrast)
        fill = _disk_fill(channels,ellipse)
        # A compact, well-filled saturated ellipse is independent shape and
        # chromatic evidence; this also rescues lids next to the paper edge.
        if ellipse in chromatic:
            ranked.append((1.65+score*.15,center))
        elif score and fill>=.86:
            ranked.append((score+fill,center))
    kept = []
    for score,center in sorted(ranked,key=lambda pair:pair[0],reverse=True):
        if all(np.linalg.norm(center-other)>.34*PITCH for other in kept):
            kept.append(center)
    return kept
