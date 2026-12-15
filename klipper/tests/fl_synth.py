"""Synthetic before/after scans for lidar.fl_analyze: a flat plate at height
0 with `layer` mm of plastic inside each polygon. `layer` may be a list with
one thickness per object (a polygon's own entry; the first polygon
containing a point wins)."""
import fake_klipper  # noqa: F401  (klipper/ on sys.path)
import lidar  # noqa: E402

NAN = float("nan")


def inside(x, y, poly):
    return lidar._in_poly(x, y, poly)


def make(objects, strips, ys, layer=0.2, z=3.2, x_dir=-1.0):
    """Distances = z - surface, NGROUPS groups per row."""
    layers = list(layer) if isinstance(layer, (list, tuple)) \
        else [layer] * len(objects)
    gx = [lidar.BIN_MIN + (g + 0.5) * lidar.GROUP * lidar.BIN
          for g in range(lidar.NGROUPS)]
    before, after = {}, {}
    for sx in strips:
        rb, ra = [], []
        for y in ys:
            b, a = [], []
            for g in range(lidar.NGROUPS):
                x = sx + x_dir * gx[g]
                h = next((layers[i] for i, p in enumerate(objects)
                          if inside(x, y, p)), 0.0)
                b.append(z)
                a.append(z - h)
            rb.append(b)
            ra.append(a)
        before[sx], after[sx] = rb, ra
    plan = {"strips": strips, "ys": ys, "x_dir": x_dir, "z_before": z,
            "z_after": z, "height": 0.2, "step": ys[1] - ys[0],
            "objects": [{"name": "o%d" % i, "polygon": p}
                        for i, p in enumerate(objects)]}
    return plan, before, after
