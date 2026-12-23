# Global localizer: find the robot pose on a known 2D map from one LiDAR scan, with no initial guess.
# Method: exhaustive correlative scan matching (every yaw, every cell, by FFT) on a coarse map, refine the best peaks on the fine map,
# check each by ray casting, accept only a clear winner. Written for the Jetson: Python 3.6, numpy 1.13, scipy 0.19.
import os
import multiprocessing as mp
import numpy as np
from scipy.ndimage import distance_transform_edt, maximum_filter, map_coordinates

# Every value below has a stated source. Accept thresholds Q_MIN, BLK_MAX, MARGIN come from test_localizer.py (see PLAN.md).
SIGMA = 0.05        # m, likelihood field width = one map cell (map res 0.05 m); LiDAR range noise is about 0.02 m
COARSE = 2          # coarse cell = 2 fine cells = 0.10 m
COARSE_RANGE = 8.0  # m, beams farther than this are ignored in the coarse search only (pad size and cost)
YAW_STEP = np.radians(1.0)   # 1 deg: a point at 8 m moves 0.14 m between steps = 1.4 coarse cells
CLEARANCE = 0.15    # m, robot centre must be at least this far from a wall cell (robot radius is 0.185 m)
TOP_PEAKS = 300     # coarse peaks refined cheaply (40 missed the true pose in 5 of 180 hard cases)
KEEP = 100          # peaks that get the second refinement stage
FINAL = 12          # of those, the best get the full-beam refinement and the ray check (all features computed on them)          # of those, the best by likelihood get the full refinement and the ray check
INLIER_DIST = 0.10  # m, a beam end is an inlier if within 2 sigma of a wall
RANK_SIGMA = 0.03   # m, width of the likelihood used to rank hypotheses: 1.5 x the LiDAR range noise (0.02 m). Tighter than SIGMA so the true pose stands out
BEAMS = 360         # beams kept (evenly spaced over the valid ones): enough for 1 deg and cheap
Q_MIN = 0.7         # min inlier fraction of the best hypothesis (rules.py, same trials)
BLK_MAX = 0.15      # max fraction of beams crossing walls. Same source
MARGIN = 0.3        # best minus next distinct hypothesis, in score() units. rules.py on 750 trials: rule E, margin 0.15 gives 1 false accept, 0.2 gives 0, 0.3 gives 0 with 92% of correct accepted. 0.3 keeps 2x slack
DISTINCT_XY = 0.5   # m, two hypotheses closer than this in x, y and DISTINCT_TH in yaw are the same one
DISTINCT_TH = np.radians(15.0)


WORKERS = int(os.environ.get("LOCALIZER_WORKERS", "4"))   # processes for the search. 1 = serial. Same results either way (inputs and order are the same)
_CTX = {}                                                  # map, scan and search arrays: set before the pool forks, so workers inherit them without pickling


def _pmap(fn, items, chunk=1):
    # fork pool, results in input order, so the output equals the serial loop
    if WORKERS <= 1 or len(items) < 2: return [fn(i) for i in items]
    pool = mp.get_context("fork").Pool(WORKERS)
    try: return pool.map(fn, items, chunksize=chunk)
    finally: pool.close(); pool.join()


def next_fast(n):
    # smallest size >= n whose only prime factors are 2, 3, 5: the FFT is fast for those (and smaller than the next power of two)
    while True:
        k = n
        for p in (2, 3, 5):
            while k % p == 0: k //= p
        if k == 1: return n
        n += 1


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Map:
    # grid: OccupancyGrid order (row 0 at the origin, y up), values 100 = wall. origin = (x, y) of cell (0, 0) corner.
    def __init__(self, grid, res, origin):
        self.res = float(res); self.origin = np.array(origin[:2], dtype=float)
        self.wall = np.asarray(grid) >= 65
        self.dist = distance_transform_edt(~self.wall) * self.res          # m to the nearest wall cell
        self.like = np.exp(-0.5 * (self.dist / SIGMA) ** 2)                # likelihood field, 1 on a wall
        self.valid = self.dist >= CLEARANCE                                 # cells the robot centre can be in
        h, w = self.wall.shape                                              # coarse field: max over each block = upper bound of the fine field
        hc, wc = -(-h // COARSE), -(-w // COARSE)
        pad = np.zeros((hc * COARSE, wc * COARSE)); pad[:h, :w] = self.like
        self.like_c = pad.reshape(hc, COARSE, wc, COARSE).max(axis=(1, 3))
        vpad = np.zeros((hc * COARSE, wc * COARSE), dtype=bool); vpad[:h, :w] = self.valid
        self.valid_c = vpad.reshape(hc, COARSE, wc, COARSE).any(axis=(1, 3))
        self.res_c = self.res * COARSE

    def cells(self, x, y):   # world metres -> fractional (row, col) of the fine grid, cell centres at integers
        return (np.asarray(y) - self.origin[1]) / self.res - 0.5, (np.asarray(x) - self.origin[0]) / self.res - 0.5

    def score(self, x, y):   # likelihood-field value at world points (bilinear, 0 outside the map)
        r, c = self.cells(x, y)
        return map_coordinates(self.like, [r, c], order=1, mode="constant", cval=0.0)

    def blocked(self, x0, y0, th, rng, margin=0.2):
        # fraction of beams whose ray passes through a wall cell before (range - margin): the map says "wall here", the scan saw past it
        n = np.maximum(((rng - margin) / self.res).astype(int), 0)
        k = np.arange(int(rng.max() / self.res) + 1)[None, :]
        use = (k >= 4) & (k < n[:, None])                                   # skip the first 0.2 m: robot's own surroundings
        s = k * self.res
        r, c = self.cells(x0 + s * np.cos(th)[:, None], y0 + s * np.sin(th)[:, None])
        ri, ci = np.round(r).astype(int), np.round(c).astype(int)
        inb = (ri >= 0) & (ri < self.wall.shape[0]) & (ci >= 0) & (ci < self.wall.shape[1])
        hit = np.zeros(ri.shape, dtype=bool); hit[inb] = self.wall[ri[inb], ci[inb]]
        return float((hit & use).any(axis=1).mean())


def prepare_scan(ranges, angle_min, angle_inc, rmin, rmax):
    # valid beams only, thinned to BEAMS. Returns (bearing, range) in the robot frame (LiDAR on the axis, yaw 0).
    r = np.asarray(ranges, dtype=float); a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < rmax - 0.1)
    r, a = r[ok], a[ok]
    if len(r) > BEAMS:
        i = np.linspace(0, len(r) - 1, BEAMS).astype(int); r, a = r[i], a[i]
    return a, r


def _coarse_chunk(span):
    c = _CTX; lo, hi = span; a, r = c["a"], c["r"]; nh, nw = c["nh"], c["nw"]
    out = np.zeros((hi - lo, c["h"], c["w"]), dtype=np.float32)
    for k in range(hi - lo):
        th = c["yaws"][lo + k]
        dx = r * np.cos(a + th) / c["m"].res_c; dy = r * np.sin(a + th) / c["m"].res_c
        T = np.zeros((nh, nw)); np.add.at(T, (np.round(dy).astype(int) % nh, np.round(dx).astype(int) % nw), 1.0)
        # correlation C[t] = sum_q T[q] L[t+q]  ->  C = irfft(conj(rfft(T)) * rfft(L))
        out[k] = np.fft.irfft2(np.conj(np.fft.rfft2(T)) * np.conj(c["FL"]), s=(nh, nw))[:c["h"], :c["w"]]
    return out


def coarse_search(m, a, r):
    # S[theta, row, col] = sum over beams of the coarse likelihood at the beam end, for a robot at that cell and yaw.
    # Cross-correlation by FFT: S = ifft(fft(L) * conj(fft(T))), T = beam-end counts at offsets from the robot (cells, wrapped).
    keep = r <= COARSE_RANGE; a, r = a[keep], r[keep]
    h, w = m.like_c.shape; R = int(np.ceil(COARSE_RANGE / m.res_c)) + 1
    nh, nw = h + R, w + R                                                   # circular size: no wrap onto real map cells
    nh, nw = [next_fast(v) for v in (nh, nw)]
    FL = np.conj(np.fft.rfft2(m.like_c, s=(nh, nw)))                        # conj(fft(L)); we use fft(T) * conj(fft(L)) then conjugate back below
    yaws = np.arange(-np.pi, np.pi, YAW_STEP)
    _CTX.update(m=m, a=a, r=r, yaws=yaws, FL=FL, h=h, w=w, nh=nh, nw=nw)
    spans = [(i, min(i + 30, len(yaws))) for i in range(0, len(yaws), 30)]   # yaw steps are independent: 30 per task
    S = np.concatenate(_pmap(_coarse_chunk, spans))
    S /= max(len(r), 1)
    S[:, ~m.valid_c] = 0.0
    return yaws, S


def top_peaks(yaws, S, k=TOP_PEAKS):
    mx = maximum_filter(S, size=(5, 5, 5), mode="wrap")                    # 5 deg x 0.5 m neighbourhood; wrap in yaw only matters at the edge
    idx = np.argwhere((S == mx) & (S > 0))
    sc = S[idx[:, 0], idx[:, 1], idx[:, 2]]
    order = np.argsort(-sc)[:k]
    return [(yaws[i], j, c, s) for (i, j, c), s in zip(idx[order], sc[order])]


def refine(m, a, r, x, y, th, levels=6, dxy=0.10, dth=np.radians(3.0)):
    # successive grid refinement on the fine likelihood field, all beams. Returns pose and mean likelihood.
    best = (x, y, th, -1.0)
    for _ in range(levels):
        gx, gy, gt = np.meshgrid(np.arange(-2, 3) * dxy, np.arange(-2, 3) * dxy, np.arange(-2, 3) * dth, indexing="ij")
        px, py, pt = best[0] + gx.ravel(), best[1] + gy.ravel(), best[2] + gt.ravel()
        ex = px[:, None] + r[None, :] * np.cos(a[None, :] + pt[:, None])
        ey = py[:, None] + r[None, :] * np.sin(a[None, :] + pt[:, None])
        sc = m.score(ex, ey).mean(axis=1)
        i = int(np.argmax(sc))
        if sc[i] > best[3]: best = (px[i], py[i], pt[i], sc[i])
        dxy *= 0.5; dth *= 0.5
    return best


def evaluate(m, a, r, x, y, th):
    if len(r) == 0: return 0.0, 0.0, 0.0
    ex = x + r * np.cos(a + th); ey = y + r * np.sin(a + th)
    d = m.dist_at(ex, ey)
    inl = float((d < INLIER_DIST).mean())
    blk = m.blocked(x, y, a + th, r)
    like = float(np.exp(-0.5 * (d / RANK_SIGMA) ** 2).mean())
    return inl, blk, like


def _dist_at(self, x, y):
    rr, cc = self.cells(x, y)
    return map_coordinates(self.dist, [rr, cc], order=1, mode="nearest")
Map.dist_at = _dist_at


def _stage1(p):
    c = _CTX; return refine(c["m"], c["a"][c["thin"]], c["r"][c["thin"]], p[0], p[1], p[2], levels=2, dxy=0.10, dth=np.radians(3.0))


def _stage2(p):
    c = _CTX; return refine(c["m"], c["a"][c["mid"]], c["r"][c["mid"]], p[0], p[1], p[2], levels=3, dxy=0.05, dth=np.radians(1.5))


def _stage3(p):
    c = _CTX; return refine(c["m"], c["a"], c["r"], p[0], p[1], p[2], levels=3, dxy=0.025, dth=np.radians(0.75))


def localize(m, ranges, angle_min, angle_inc, rmin, rmax, extra=()):
    # Returns dict: ok, pose (x, y, yaw), inlier, blocked, margin, reason, hypotheses (sorted).
    a, r = prepare_scan(ranges, angle_min, angle_inc, rmin, rmax)
    if len(r) < 60: return {"ok": False, "reason": "too few valid beams (%d)" % len(r), "hypotheses": []}
    yaws, S = coarse_search(m, a, r)
    hyp = []
    thin = np.linspace(0, len(r) - 1, min(len(r), 60)).astype(int)          # stage 1: 60 beams, 2 levels (Jetson: numpy 1.13 is about 12x slower than this PC)
    mid = np.linspace(0, len(r) - 1, min(len(r), 120)).astype(int)         # stage 2: 120 beams
    _CTX.update(m=m, a=a, r=r, thin=thin, mid=mid)
    starts = []
    for th, ir, ic, _ in top_peaks(yaws, S):
        x = m.origin[0] + (ic + 0.5) * m.res_c; y = m.origin[1] + (ir + 0.5) * m.res_c     # coarse cell centre in world metres
        starts.append((x, y, th))
    stage1 = _pmap(_stage1, starts, chunk=8)
    stage1.sort(key=lambda p: -p[3])
    stage2 = _pmap(_stage2, [p[:3] for p in stage1[:KEEP]], chunk=4)
    stage2.sort(key=lambda p: -p[3])
    finals = _pmap(_stage3, [p[:3] for p in stage2[:FINAL]])
    for x, y, th, _ in finals:
        # final refinement can slide a pose by a few cm toward a wall, so the final check is half the search clearance
        if m.dist[np.clip(np.round(m.cells(x, y)[0]).astype(int), 0, m.dist.shape[0] - 1), np.clip(np.round(m.cells(x, y)[1]).astype(int), 0, m.dist.shape[1] - 1)] < CLEARANCE / 2:
            continue
        inl, blk, like = evaluate(m, a, r, x, y, th)
        hyp.append({"pose": (x, y, wrap(th)), "inlier": inl, "blocked": blk, "like": like})
    for x, y, th in extra:      # poses the caller already believes (e.g. AMCL's): refined like the rest, so the comparison is fair
        x, y, th, _ = refine(m, a, r, x, y, th, levels=3, dxy=0.05, dth=np.radians(1.5))
        inl, blk, like = evaluate(m, a, r, x, y, th)
        hyp.append({"pose": (x, y, wrap(th)), "inlier": inl, "blocked": blk, "like": like})
    res = decide(hyp)
    res["raw"] = hyp
    return res


def score(h):
    # ranking score of one refined hypothesis
    return h["inlier"] + h["like"] - h["blocked"]   # inlier fraction + tight likelihood - beams through walls. Rule E in rules.py


def decide(hyp):
    # From refined hypotheses (features computed once) to the answer. Kept separate so test sweeps can try rules without re-running the search.
    hyp = sorted([dict(h, q=score(h)) for h in hyp], key=lambda h: -h["q"])
    distinct = []
    for h in hyp:   # merge duplicates: keep the best of each cluster
        if all(np.hypot(h["pose"][0] - d["pose"][0], h["pose"][1] - d["pose"][1]) > DISTINCT_XY or abs(wrap(h["pose"][2] - d["pose"][2])) > DISTINCT_TH for d in distinct):
            distinct.append(h)
    if not distinct: return {"ok": False, "reason": "no candidate", "hypotheses": []}
    best = distinct[0]; margin = best["q"] - (distinct[1]["q"] if len(distinct) > 1 else 0.0)
    reason = "ok"
    if best["inlier"] < Q_MIN: reason = "poor fit (inlier %.2f < %.2f)" % (best["inlier"], Q_MIN)
    elif best["blocked"] > BLK_MAX: reason = "poor fit (%.2f of beams cross walls)" % best["blocked"]
    elif margin < MARGIN: reason = "ambiguous (second pose within %.2f)" % margin
    return {"ok": reason == "ok", "pose": best["pose"], "inlier": best["inlier"], "blocked": best["blocked"], "margin": margin, "reason": reason, "hypotheses": distinct}
