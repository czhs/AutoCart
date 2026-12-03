"""Basket -> table place with the current module geometry + re-routed loop + raised bin (floor 230, rim 270) as an obstacle
(bottom_frame_reach.table_place method: 50 mm item, top-down or tilted, stage parts beyond the edge must stay over the top)."""
import os, sys, json
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)


def job(a):
    import bfmodel as C
    import bottom_frame_reach as R
    edge, top, d = a
    orig = R.boxes_for
    R.boxes_for = lambda b, r, z, extra=(): orig(None, r, z, extra=list(extra) + C.bin_boxes(230.0, depth=40.0) + C.loop_boxes(r, z))
    r = R.table_place(edge, top, d)
    return dict(edge_x=edge, top_z=top, depth=d, ok=r.get("ok"), r=r.get("r"), z_arm=r.get("z_arm"), tilt=r.get("tilt_deg"),
                sf_12V_hot=r.get("sf_12V_hot"), max_item_sf3_kg=r.get("max_item_sf3_kg"), limiting=r.get("limiting"), margin=r.get("margin"))


if __name__ == "__main__":
    jobs = [(e, t, d) for e in (340.0, 420.0) for t in (720.0, 760.0) for d in (100.0, 200.0)]
    with ProcessPoolExecutor(8) as ex:
        res = list(ex.map(job, jobs))
    for r in res:
        print(r, flush=True)
    json.dump(res, open(os.path.join(HERE, "table_results.json"), "w"), indent=1)
