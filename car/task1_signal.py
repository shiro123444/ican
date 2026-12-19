"""Fast independent check of the horizontal red / amber / green fixture.

The centre amber lens anchors scale and location. An illuminated lamp may
have a white centre from overexposure, so require a coloured surround too.
No state is carried between images. Require evidence for both lenses even at the left edge.
"""
import cv2
import numpy as np


def signal(frame):
    height, width = frame.shape[:2]
    if width > 480:
        frame = cv2.resize(frame, (384, round(height*384/width)), interpolation=cv2.INTER_AREA)
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    amber = cv2.inRange(hsv, (7, 68, 55), (30, 255, 255))
    amber = cv2.morphologyEx(amber, cv2.MORPH_CLOSE, np.ones((3,3), np.uint8))
    states = []
    for contour in cv2.findContours(amber, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
        x,y,bw,bh = cv2.boundingRect(contour)
        if (not .015*w <= bw <= .195*w or not .50 < bw/bh < 1.60 or y>.69*h
                or cv2.contourArea(contour) < .43*bw*bh):
            continue
        cx,cy = x+bw/2,y+bh/2
        # Lamp centres are roughly two diameters apart on this housing.
        d = .75*bw+.25*bh
        if cx-1.65*d<0 or cx+2.18*d>=w or cy-.48*d<0 or cy+.62*d>=h:
            continue
        # Strong oblique views compress the horizontal spacing and
        # displace the outer lamps in opposite vertical directions.
        slopes = (0., .55, -.55) if bw < .80*bh else (0.,)
        candidates = set()
        for slope in slopes:
            # Keep the entire search vertically inside the image. This
            # also prevents a negative slice end wrapping to the far edge.
            extent = (abs(slope)*2.06 + .72)*d
            if cy < extent or cy+extent >= h:
                continue
            def patch(k,r):
                u,v = round(cx+k*d),round(cy+slope*k*d)
                a = max(1,round(r*d))
                return hsv[max(0,v-a):min(h,v+a+1), max(0,u-a):min(w,u+a+1)]
            # Bloom next to a lit lens can brighten one of the dark gaps.
            gaps = [np.median(patch(k,.20)[:,:,2]) for k in (-1.,1.)]
            # A bright halo can fill the complete gap beside the active LED.
            # Keep the dark gap on the opposite side as a housing check.
            if min(gaps)>145:
                continue
            def lamp(side):
                # Search only within the expected lens. Perspective and roll
                # move a bright core vertically by several pixels at long range.
                surround = patch(side*2.06,.72)
                radius = max(1,round(.29*d))
                size = 2*radius+1
                # Even with a clipped left lens, inspect the visible fragment
                # for a lit red core. Missing evidence cannot certify green.
                if side < 0 and cx < 2.18*d:
                    radius = min(max(1, round(.16*d)), (surround.shape[1]-1)//2)
                    size = 2*radius+1
                if size < 3 or min(surround.shape[:2]) < size:
                    return False, False, 0.
                strength = cv2.blur(surround[:,:,2], (size,size))
                inner = strength[radius:-radius,radius:-radius]
                _,_,_,(u,v) = cv2.minMaxLoc(inner)
                centre = surround[v:v+size,u:u+size]
                hue,sat,val = cv2.split(surround)
                tint = ((hue<=10)|(hue>=166)) if side<0 else ((hue>=42)&(hue<=103))
                # Require a bright core relative to the other lens, plus
                # chromatic support around it even if the core clips white.
                lit = np.mean(centre[:,:,2]>185)>.48
                coloured = np.mean(tint & (sat>=48) & (val>110))>.105
                # An unlit lens must still have the expected colour.
                lens = np.mean(tint & (sat>=42) & (val>26))>.09
                return lit and coloured, lens, float(np.median(centre[:,:,2]))
            red, r_lens, rv = lamp(-1)
            green, g_lens, gv = lamp(1)
            if red and not green and g_lens and gv<185 and gaps[1]<145 and rv-gv>60:
                candidates.add('RED')
            if cx < 2.18*d:
                edge = patch(-2.06,.72)
                # A sliver of bright red or white bloom vetoes release.
                if np.mean(edge[:,:,2] > 185) > .03:
                    continue
            if green and not red and r_lens and rv<185 and gaps[0]<145 and gv-rv>60:
                candidates.add('GREEN')
        states.extend(candidates)
    if len(states) == 1:
        return states[0]
    if states:
        return 'UNKNOWN'
    return _top_clipped_signal(hsv, amber, w)


def _top_clipped_signal(hsv, amber, width):
    """Fallback when the lamp housing touches the top image border (y == 0)."""
    states = []
    for contour in cv2.findContours(amber, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
        area = cv2.contourArea(contour)
        if area <= 10:
            continue
        x, y, d, bh = cv2.boundingRect(contour)
        if y != 0 or not .05*width <= d <= .19*width or not .25 <= bh/d <= .88 or area < .48*d*bh:
            continue
        cx = x + d/2
        if cx < 2.47*d or cx + 2.47*d >= width:
            continue

        def patch(k, rad=.45):
            u = cx + k*d
            return hsv[:round(.48*d), round(u - rad*d):round(u + rad*d)]

        def metrics(k):
            hu, sa, va = cv2.split(patch(k))
            hue = ((hu <= 10) | (hu >= 166)) if k < 0 else ((hu >= 42) & (hu <= 103))
            support = np.mean(hue & (sa >= 42) & (va > 45))
            halo = np.mean(hue & (sa >= 42) & (va > 125))
            bright = np.mean(va > 190)
            return support, halo, bright, np.median(va)

        red, green = metrics(-2), metrics(2)
        for state, lit, off, k in (('RED', red, green, 1), ('GREEN', green, red, -1)):
            if (lit[1] < .065 or lit[2] < .38 or lit[3] < 177
                    or off[0] < .25 or off[2] > .03 or lit[3] - off[3] < 60):
                continue
            if np.median(patch(k, .23)[:, :, 2]) > 130:
                continue
            states.append(state)
    return states[0] if len(states) == 1 else 'UNKNOWN'

