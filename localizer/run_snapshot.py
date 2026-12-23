import time, numpy as np, localizer as L
d = np.load("data/snap1.npz"); m = L.Map(d["map"], d["res"], d["origin"]); a0, a1, inc, rmin, rmax = d["scan_info"]
truth = d["map_to_base"]; t0 = time.time()
res = L.localize(m, np.median(d["scans"], axis=0), a0, inc, rmin, rmax)
print("time %.2f s" % (time.time() - t0)); print("truth", truth)
print("result", res["ok"], res["reason"], res.get("pose"), "inl %.2f blk %.2f margin %.2f" % (res.get("inlier", 0), res.get("blocked", 0), res.get("margin", 0)))
for h in res["hypotheses"][:5]: print("  hyp", np.round(h["pose"], 3), "inl %.2f blk %.2f" % (h["inlier"], h["blocked"]))
