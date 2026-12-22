"""Marker recognition shared by photo and live review. Unknown tags never invent an ID."""
import cv2 as cv
import numpy as np

from sokoban import HEADINGS

PITCH = 100
MARGIN = 45

# Larger predefined ArUco dictionaries contain the smaller families' entries.
# Scan one dictionary per nested family, plus all independent installed families.
def dictionary_names():
    aliases = {}
    for name in sorted(dir(cv.aruco)):
        if name.startswith("DICT_"):
            aliases.setdefault(getattr(cv.aruco, name), name)
    return tuple(aliases.values())


DICTIONARIES = ("Auto",) + dictionary_names()


def auto_dictionaries():
    return [name for name in dictionary_names()
            if not name.startswith(("DICT_4X4_", "DICT_5X5_", "DICT_6X6_", "DICT_7X7_"))
            or name.endswith("_1000")]


def project(points, matrix):
    return cv.perspectiveTransform(np.asarray(points, dtype=np.float32).reshape(-1, 1, 2), matrix).reshape(-1, 2)


def square_candidates(warped, vision):
    """Find unclassified dark square frames with bright interiors at grid nodes.
    Used only as review candidates, never as decoded tags.
    """
    gray = cv.cvtColor(warped, cv.COLOR_BGR2GRAY)
    hsv = cv.cvtColor(warped, cv.COLOR_BGR2HSV)
    red = cv.inRange(hsv, (0,75,55), (12,255,255)) | cv.inRange(hsv, (165,75,55), (179,255,255))
    found = set()
    # Multiple thresholds accommodate shadows and uneven lighting.
    for threshold in (65, 95, 125):
        mask = cv.inRange(gray, 0, threshold)
        contours, hierarchy = cv.findContours(mask, cv.RETR_TREE, cv.CHAIN_APPROX_SIMPLE)
        if hierarchy is None:
            continue
        for i, contour in enumerate(contours):
            if hierarchy[0][i][3] >= 0:
                continue
            x, y, w, h = cv.boundingRect(contour)
            if not (.24*PITCH <= min(w,h) <= max(w,h) <= .72*PITCH and .73 <= w/h <= 1.37):
                continue
            if cv.contourArea(contour) < .68*w*h:
                continue
            polygon = cv.approxPolyDP(contour, .045*cv.arcLength(contour, True), True)
            if len(polygon) != 4 or not cv.isContourConvex(polygon):
                continue
            child = hierarchy[0][i][2]
            while child >= 0:
                hole = contours[child]
                hx,hy,hw,hh = cv.boundingRect(hole)
                if (.12 <= cv.contourArea(hole)/cv.contourArea(contour) <= .8
                        and .55 <= hw/hh <= 1.8
                        and abs(hx+hw/2-x-w/2) < .2*w and abs(hy+hh/2-y-h/2) < .2*h):
                    pos = vision.cell([x+w/2,y+h/2])
                    if pos is not None:
                        found.add(tuple(pos))
                    break
                child = hierarchy[0][child][0]
            # Secondary evidence: a red body surrounding a dark, high-contrast
            # square. A red cup by itself is not a robot candidate.
            pos = vision.cell([x+w/2,y+h/2])
            if pos is not None and tuple(pos) not in found:
                pad = max(3, round(.25*max(w,h)))
                roi = red[max(0,y-pad):y+h+pad,max(0,x-pad):x+w+pad]
                inside = gray[y:y+h,x:x+w]
                if np.mean(roi > 0) >= .045 and np.mean(inside > 170) >= .07:
                    found.add(tuple(pos))
    return found


def detect_robots(frame, vision, corners, dictionary="Auto", petoi_id=None, cap_ids=(), unknown=None):
    """Return decoded robots (also tagged cups/Petoi); collect unresolved cells if requested.

    Auto uses exact matches to avoid guesses across marker families. Conflicting IDs
    or headings, duplicate IDs, and unaligned robot tags need human review.
    """
    x,y,w,h = cv.boundingRect(np.asarray(corners,dtype=np.float32))
    pad = max(16, round(.55*max(w/(vision.cols-1),h/(vision.rows-1))))
    left,top = max(0,x-pad),max(0,y-pad)
    gray = cv.cvtColor(frame[top:y+h+pad,left:x+w+pad],cv.COLOR_BGR2GRAY)
    available = auto_dictionaries() if dictionary == "Auto" else [dictionary]
    if any(not hasattr(cv.aruco,name) for name in available):
        raise ValueError("Marker dictionary is not supported by this OpenCV version.")
    detectors = []
    for name in available:
        params = cv.aruco.DetectorParameters()
        if dictionary == "Auto":
            params.errorCorrectionRate = 0
        detectors.append(cv.aruco.ArucoDetector(cv.aruco.getPredefinedDictionary(getattr(cv.aruco,name)),params))
    scale_limit = 1800/max(gray.shape)
    hits = {}
    # First scan natural grayscale; second pass enlarges and enhances local contrast.
    for pass_index, scale in enumerate((min(1,scale_limit), min(2,scale_limit))):
        sampled = cv.resize(gray,None,fx=scale,fy=scale,interpolation=cv.INTER_AREA if scale < 1 else cv.INTER_CUBIC)
        if pass_index:
            sampled = cv.createCLAHE(clipLimit=2.0,tileGridSize=(8,8)).apply(sampled)
            sampled = cv.addWeighted(sampled,1.45,cv.GaussianBlur(sampled,(0,0),1),-.45,0)
        for detector in detectors:
            tags, ids, _ = detector.detectMarkers(sampled)
            if ids is None:
                continue
            for tag, ident in zip(tags,ids.ravel().tolist()):
                points = (tag.reshape(4,2)/scale+(left,top)).astype(np.float32)
                lengths = np.linalg.norm(points-np.roll(points,1,axis=0),axis=1)
                if min(lengths)<5 or min(lengths)/max(lengths)<.58:
                    continue
                points = project(points,vision.matrix)
                center = points.mean(axis=0)
                pos = vision.cell(center)
                if ident == petoi_id:
                    grid = vision.grid_position(center)
                    if -.45 <= grid[0] <= vision.cols-.55 and -.45 <= grid[1] <= vision.rows-.55:
                        pos = np.rint(grid).astype(int).tolist()
                    if pos is not None:
                        hits.setdefault(tuple(pos),set()).add((ident,"N"))
                    continue
                if pos is None:
                    continue
                axis = points[0]+points[1]-points[2]-points[3]
                angle = np.degrees(np.arctan2(axis[0],-axis[1]))
                quarter = round(angle/90)
                heading = HEADINGS[quarter%4] if ident in cap_ids or abs(angle-90*quarter)<=27 else None
                hits.setdefault(tuple(pos),set()).add((ident,heading))
    found, unresolved = {}, set()
    by_id = {}
    for pos, readings in hits.items():
        if len(readings) != 1:
            unresolved.add(pos)
            continue
        ident, heading = next(iter(readings))
        if heading is None:
            unresolved.add(pos)
            continue
        by_id.setdefault(ident, []).append((pos,heading))
    for ident, poses in by_id.items():
        if len(poses) != 1:
            unresolved.update(pos for pos,_ in poses)
        else:
            pos,heading = poses[0]
            found[ident] = dict(id=ident,pos=list(pos),heading=heading)
    if unknown is not None:
        warped = cv.warpPerspective(frame,vision.matrix,vision.size)
        unresolved |= square_candidates(warped,vision) - {tuple(bot["pos"]) for bot in found.values()}
        unknown.update(unresolved)
    return found
