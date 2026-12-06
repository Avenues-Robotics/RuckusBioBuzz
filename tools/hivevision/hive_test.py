import sys, math, cv2, numpy as np

RED = [((0, 110, 70), (8, 255, 255)), ((165, 110, 70), (180, 255, 255))]
BLUE = [((100, 110, 50), (128, 255, 255))]
WORK_WIDTH = 320
MIN_WIDTH_FRAC = 0.06
MAX_FILL = 0.40
MIN_ASPECT = 0.6
MAX_ASPECT = 4.0
MAX_OFFSET_FRAC = 0.45
CLOSE_PX = 2
SOLID_PX = 4
MIN_SIZE_OF_BIGGEST = 0.5
HFOV_DEG = 55
MIDLINE_FRAC = 0.5


def find_hive(bgr, alliance, midline_frac=MIDLINE_FRAC):
    scale = WORK_WIDTH / bgr.shape[1]
    small = cv2.resize(bgr, (WORK_WIDTH, int(round(bgr.shape[0] * scale))), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in (RED if alliance == "red" else BLUE):
        mask |= cv2.inRange(hsv, lo, hi)
    solid = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * SOLID_PX + 1, 2 * SOLID_PX + 1)))
    solid = cv2.dilate(solid, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    mask = cv2.bitwise_and(mask, cv2.bitwise_not(solid))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * CLOSE_PX + 1, 2 * CLOSE_PX + 1))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    w_img = small.shape[1]
    mid = midline_frac * w_img
    best, cands = None, []
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        if w < MIN_WIDTH_FRAC * w_img:
            continue
        fill = cv2.countNonZero(mask[y:y + h, x:x + w]) / float(w * h)
        aspect = w / float(h)
        ok = fill <= MAX_FILL and MIN_ASPECT <= aspect <= MAX_ASPECT
        cx = x + w / 2.0
        off = cx - mid
        cands.append((x, y, w, h, fill, aspect, ok))
    biggest = max([c[2] for c in cands if c[6]], default=0)
    for (x, y, w, h, fill, aspect, ok) in cands:
        off = x + w / 2.0 - mid
        if ok and w >= MIN_SIZE_OF_BIGGEST * biggest and abs(off) <= MAX_OFFSET_FRAC * w_img and (best is None or abs(off) < abs(best[0])):
            best = (off, x, y, w, h)
    f = (w_img / 2.0) / math.tan(math.radians(HFOV_DEG / 2))
    if best is None:
        return None, cands, small, mask
    off, x, y, w, h = best
    return {"offset_px": off / scale, "angle_deg": math.degrees(math.atan(off / f)), "box": (x, y, w, h)}, cands, small, mask


if __name__ == "__main__":
    out_dir = sys.argv[1]
    for path in sys.argv[2:]:
        img = cv2.imread(path)
        tiles = []
        for alliance in ("red", "blue"):
            res, cands, small, mask = find_hive(img, alliance)
            vis = small.copy()
            for (x, y, w, h, fill, aspect, ok) in cands:
                cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 200, 0) if ok else (0, 0, 0), 1)
            cv2.line(vis, (vis.shape[1] // 2, 0), (vis.shape[1] // 2, vis.shape[0]), (255, 255, 255), 1)
            if res:
                x, y, w, h = res["box"]
                cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 255), 2)
                cv2.line(vis, (x + w // 2, 0), (x + w // 2, vis.shape[0]), (0, 255, 255), 1)
            print(path.split("/")[-1], alliance, "FOUND" if res else "none",
                  "" if not res else "offset %.0f px  angle %.1f deg" % (res["offset_px"], res["angle_deg"]),
                  "| cands:", [(w, h, round(fi, 2), round(a, 1), ok) for (x, y, w, h, fi, a, ok) in cands])
            tiles.append(np.hstack([vis, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)]))
        cv2.imwrite(out_dir + "/" + path.split("/")[-1].split(".")[0] + "_hive.png", np.vstack(tiles))
