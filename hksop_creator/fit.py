"""Recover proper rigid placements from indexed assembly measurements (CAD extra)."""

from collections import Counter
from itertools import product
from math import pi

import numpy as np


def transform(x, origin, y):
    return np.column_stack((x, y - x @ origin))


def pose(a, b):
    u, _, vt = np.linalg.svd((a - a.mean(0)).T @ (b - b.mean(0)))
    v = vt.T.copy()
    if np.linalg.det(v @ u.T) < 0:
        v[:, -1] *= -1
    return transform(v @ u.T, a.mean(0), b.mean(0))


def rotation(frame):
    u, _, vt = np.linalg.svd(frame)
    return u @ vt


def apply(m, points):
    return points @ m[:, :3].T + m[:, 3]


def dimensions(item):
    v = item["volume"]
    inertia = np.array(item["inertia"])
    values, axes = np.linalg.eigh(inertia)
    return np.array([v, sum(f[0] for f in item["faces"]), *values]), axes


def metric(x, y):
    return np.abs(x - y) / np.maximum(0.0001, np.maximum(np.abs(x), np.abs(y)))


class Shape:
    def __init__(self, item):
        self.data = item
        self.center = np.asarray(item["center"])
        self.stats, self.axes = dimensions(item)
        self.points = np.array(item["points"]).reshape(-1, 3)
        self.faces = np.array(item["faces"]).reshape(-1, 4)
        self.inertia = np.array(item["inertia"])
        self.samples = np.vstack((self.points, self.faces[:, 1:]))
        self.radii = np.linalg.norm(self.samples - self.center, axis=1)

    def compatible(self, target):
        d = metric(self.stats, target.stats)
        return d[0] <= 0.01 and d[1] <= 0.012 and np.max(d[2:]) < 0.035


def _basis(x, y):
    a = x / np.linalg.norm(x)
    normal = np.cross(a, y)
    length = np.linalg.norm(normal)
    if length < 1e-6:
        return None
    n = normal / length
    return np.column_stack((a, np.cross(n, a), n))


def _frames(s, t):
    for signs in product((1, -1), repeat=3):
        m = (t.axes * signs) @ s.axes.T
        if np.linalg.det(m) > 0:
            yield m
    # Use non-collinear landmarks when principal moments have a repeated value.
    if len(s.samples) < 2 or len(t.samples) < 2:
        return
    a = s.samples - s.center
    b = t.samples - t.center
    choices = []
    for i in np.linspace(0, len(a) - 1, min(32, len(a)), dtype=int):
        if s.radii[i] < 0.1:
            continue
        ids = np.flatnonzero(abs(t.radii - s.radii[i]) < 0.012)
        if 0 < len(ids) <= 12:
            choices.append((len(ids), -s.radii[i], i, ids))
    choices.sort(key=lambda j: j[:3])
    seen = set()
    for _, _, i, ix in choices[:4]:
        tests = sorted(choices, key=lambda j: -np.linalg.norm(np.cross(a[i], a[j[2]])))
        for _, _, j, jx in tests[:3]:
            source = _basis(a[i], a[j])
            if source is None:
                continue
            for k, second in product(ix, jx):
                if abs(np.linalg.norm(a[j] - a[i]) - np.linalg.norm(b[second] - b[k])) > 0.02:
                    continue
                dest = _basis(b[k], b[second])
                if dest is not None:
                    m = dest @ source.T
                    key = tuple(np.round(m, 5).ravel())
                    if key not in seen:
                        seen.add(key)
                        yield m
                        if len(seen) >= 24:
                            return


def _pairs(a, b, m, eps):
    """Mutual landmark correspondences. Exporters can split circular faces."""
    if not len(a) or not len(b):
        return np.empty((0, 3)), np.empty((0, 3))
    if len(a) > 160:
        a = a[np.linspace(0, len(a) - 1, 160, dtype=int)]
    points = apply(m, a)
    if len(b) > 700:
        order = np.argsort(b[:, 0])
        bx = b[order, 0]
        low = np.searchsorted(bx, points[:, 0] - eps)
        high = np.searchsorted(bx, points[:, 0] + eps)
        src, dst = [], []
        for i in np.flatnonzero(high > low):
            bi = order[low[i] : high[i]]
            d = np.sum((points[i] - b[bi]) ** 2, axis=1)
            if d.min() < eps**2:
                src.append(i)
                dst.append(bi[d.argmin()])
        return a[src], b[dst]
    d = np.sum((points[:, None, :] - b[None, :, :]) ** 2, axis=2)
    ix = np.argmin(d, axis=1)
    good = np.flatnonzero(d[np.arange(len(ix)), ix] < eps**2)
    return a[good], b[ix[good]]


def _score(s, t, m, eps=0.015):
    f, g = (s, t) if len(s.samples) <= len(t.samples) else (t, s)
    n = m if f is s else np.column_stack((m[:, :3].T, -m[:, :3].T @ m[:, 3]))
    a, b = _pairs(f.samples, g.samples, n, eps)
    return len(a) / min(160, max(len(f.samples), 1)), a, b, f is s


def _tensordiff(s, t, r):
    return float(
        np.linalg.norm(r @ s.inertia @ r.T - t.inertia) / max(1.0, np.linalg.norm(t.inertia))
    )


def single(s, t):
    if not s.compatible(t):
        return None
    # Some STEP exports split the same face at another seam. Use a shared
    # vertex frame only if the full vertices and face centres also agree.
    if (
        len(s.points) == len(t.points)
        and 3 <= len(s.points) <= 800
        and len(s.faces) == len(t.faces)
    ):
        src_center = s.center
        dst_center = t.center
        s.center = s.points.mean(0)
        t.center = t.points.mean(0)
        old = (s.radii, t.radii)
        s.radii = np.linalg.norm(s.samples - s.center, axis=1)
        t.radii = np.linalg.norm(t.samples - t.center, axis=1)
        try:
            for r in _frames(s, t):
                m = transform(r, s.center, t.center)
                if _score(s, t, m, 0.0002)[0] > 0.999 and _tensordiff(s, t, r) < 0.005:
                    return m
        finally:
            s.center, t.center = src_center, dst_center
            s.radii, t.radii = old
    best = None
    for r in _frames(s, t):
        if _tensordiff(s, t, r) > 0.035:
            continue
        m = transform(r, s.center, t.center)
        score, a, b, direct = _score(s, t, m, 0.065)
        if score >= 0.15 and len(a) >= 3:
            if not direct:
                a, b = b, a
            if np.linalg.matrix_rank(a - a.mean(0), tol=1.0e-5) >= 2:
                fit = pose(a, b)
                if np.max(abs(fit[:, :3] - r)) < 0.05:
                    m = fit
        score, a, b, direct = _score(s, t, m, 0.012)
        if score < 0.28 or np.linalg.norm(apply(m, s.center) - t.center) > 0.035:
            continue
        if _tensordiff(s, t, m[:, :3]) > 0.024:
            continue
        if best is None or score > best[0]:
            best = (score, m)
        if score > 0.99:
            break
    return None if best is None else best[1]


def group(src, dst, available):
    """Locate one component by several independently concordant mass centres."""
    if len(src) < 3:
        return {}
    fits = {i: [j for j in available if s.compatible(dst[j])] for i, s in enumerate(src)}
    ids = sorted([i for i in fits if fits[i]], key=lambda i: (len(fits[i]), -src[i].stats[0]))
    if len(ids) < 3:
        return {}
    a = np.array([s.center for s in src])
    b = np.array([t.center for t in dst])
    best = {}

    def agree(m):
        out = {}
        rest = set(available)
        x = apply(m, a)
        for i in ids:
            candidates = [j for j in fits[i] if j in rest and np.max(abs(b[j] - x[i])) < 0.045]
            if not candidates:
                continue
            j = min(candidates, key=lambda j: np.linalg.norm(x[i] - b[j]))
            if _tensordiff(src[i], dst[j], m[:, :3]) < 0.03:
                out[i] = j
                rest.remove(j)
        return out

    for i in ids[:5]:
        order = sorted(ids, key=lambda j: -np.linalg.norm(a[j] - a[i]) / len(fits[j]))
        for j in order[:4]:
            if i == j:
                continue
            others = sorted(
                ids,
                key=lambda k: -np.linalg.norm(np.cross(a[j] - a[i], a[k] - a[i])) / len(fits[k]),
            )
            for k in others[:3]:
                if k in (i, j):
                    continue
                if np.linalg.norm(np.cross(a[j] - a[i], a[k] - a[i])) < 0.01:
                    continue
                for s in fits[i]:
                    for t in fits[j]:
                        if abs(np.linalg.norm(b[s] - b[t]) - np.linalg.norm(a[i] - a[j])) > 0.06:
                            continue
                        for u in fits[k]:
                            if len({s, t, u}) < 3:
                                continue
                            if (
                                abs(np.linalg.norm(b[s] - b[u]) - np.linalg.norm(a[i] - a[k]))
                                > 0.06
                            ):
                                continue
                            if (
                                abs(np.linalg.norm(b[t] - b[u]) - np.linalg.norm(a[j] - a[k]))
                                > 0.06
                            ):
                                continue
                            m = pose(a[[i, j, k]], b[[s, t, u]])
                            match = agree(m)
                            if len(match) > len(best):
                                best = match
                                if len(best) == len(ids):
                                    break
                        if len(best) == len(ids):
                            break
                    if len(best) == len(ids):
                        break
                if len(best) == len(ids):
                    break
            if len(best) == len(ids):
                break
        if len(best) == len(ids):
            break
    if len(best) < 3:
        return {}
    m = pose(a[list(best)], b[list(best.values())])
    # A nearly collinear centre set can leave a residual rotation about its axis.
    matched = agree(m)
    if len(matched) >= 3:
        major = max(matched, key=lambda i: src[i].stats[0])
        ref = src[major]
        target = dst[matched[major]]
        angle_fit = single(ref, target)
        if angle_fit is not None:
            refined = agree(angle_fit)
            if (
                refined == matched
                and _score(ref, target, angle_fit)[0] > _score(ref, target, m)[0] + 0.03
            ):
                m = angle_fit
    result = {}
    for i, j in matched.items():
        frame = m
        if len(matched) <= 5 and _score(src[i], dst[j], m)[0] < 0.95:
            candidate = single(src[i], dst[j])
            if candidate is not None and _score(src[i], dst[j], candidate)[0] > 0.95:
                frame = candidate
        result[i] = (j, frame)
    return result


def match(src, dst, available):
    remaining = set(available)
    paired = group(src, dst, remaining) if len(src) >= 3 else {}
    remaining.difference_update(v[0] for v in paired.values())
    for i, s in sorted(enumerate(src), key=lambda it: -it[1].stats[0]):
        if i in paired:
            continue
        fits = sorted(
            (float(np.max(metric(s.stats, dst[j].stats))), j)
            for j in remaining
            if s.compatible(dst[j])
        )
        for _, j in fits[:5]:
            m = single(s, dst[j])
            if m is not None:
                paired[i] = (j, m)
                remaining.remove(j)
                break
    return paired


def cylinder(s):
    """Plain rotational blank with measured cap areas, common axis and correct mass."""
    if len(s.faces) != 3:
        return None
    for i, j in [(0, 1), (0, 2), (1, 2)]:
        a, b = s.faces[[i, j]]
        if abs(a[0] - b[0]) > 1e-5 or a[0] <= 0:
            continue
        h = np.linalg.norm(a[1:] - b[1:])
        r = np.sqrt(a[0] / pi)
        if (
            h < 0.05
            or abs(h * a[0] - s.stats[0]) > 1.0e-4
            or abs(2 * pi * r * h - s.faces[3 - i - j, 0]) > 1.0e-4
        ):
            continue
        if np.linalg.norm((a[1:] + b[1:]) / 2 - s.center) > 1e-6:
            continue
        return dict(
            radius_mm=round(float(r), 7),
            length_mm=round(float(h), 7),
            base=a[1:].tolist(),
            axis=((b[1:] - a[1:]) / h).round(11).tolist(),
        )


def describe(t):
    return dict(
        volume_mm3=t.data["volume"],
        area_mm2=round(float(t.stats[1]), 7),
        center_mm=t.center.tolist(),
        bounds_mm=t.data["bounds"],
    )


def register(kit, measurements, sources, supplement):
    import json
    from functools import lru_cache

    @lru_cache(maxsize=80)
    def read(digest):
        path = measurements / (digest + ".json")
        if not path.exists():
            return None
        data = json.loads(path.read_text())
        if data["sha256"] != digest:
            raise ValueError("Source mismatch")
        return data, [Shape(s) for s in data["solids"]]

    h = kit["geometry"]["planning_model"]["source_sha256"]
    target, dst = read(h)
    available = set(range(len(dst)))
    occurrences = []
    missing = []
    for entry in kit["bom"] + supplement:
        key = entry["id"]
        # The catalog unit for MOPC-5.6-P4 is a bag of four identical pieces.
        pieces = entry["quantity"] * (4 if key == "lbtek-mopc-5p6-p4" else 1)
        for ordinal in range(pieces):
            best = None
            for option in sources.get(key, []):
                source = read(option["sha256"])
                if not source or not source[1] or not available:
                    continue
                data, src = source
                # Only infer the pose of a known BOM member.
                candidates = match(src, dst, available)
                if not candidates:
                    continue
                err = max(
                    float(np.max(metric(src[i].stats, dst[j].stats)))
                    for i, (j, _) in candidates.items()
                )
                rank = (len(candidates) / len(src), len(candidates), -err)
                if best is None or rank > best[0]:
                    best = rank, option, data, src, candidates
            if best is None:
                missing.append(key)
                continue
            _, opt, data, src, pairs = best
            poses = []
            seen = {}
            for i, (j, m) in sorted(pairs.items()):
                values = tuple(float(x) for x in m.round(11).flatten())
                if values not in seen:
                    seen[values] = len(poses)
                    poses.append(dict(transform=list(values), pairs=[]))
                poses[seen[values]]["pairs"].append([i, j])
            available.difference_update(v[0] for v in pairs.values())
            occurrences.append(
                dict(
                    id=key,
                    instance=ordinal + 1,
                    sha256=opt["sha256"],
                    source_solids=len(src),
                    free_faces=data["free_faces"],
                    poses=poses,
                )
            )
    changes = []
    # Matched housings with one known revision difference. Never report as the original.
    for row in occurrences:
        if row["id"] not in ("thorlabs-pt1m-purchased-stage", "crm-1as"):
            continue
        sid, vol = (41, 304.2284) if row["id"].startswith("thorlabs") else (4, 4549.2722)
        if any(i == sid for p in row["poses"] for i, j in p["pairs"]):
            continue
        s = read(row["sha256"])[1][sid]
        main = max(row["poses"], key=lambda p: len(p["pairs"]))
        if len(main["pairs"]) < 7:
            continue
        expected = apply(np.array(main["transform"]).reshape(3, 4), s.center)
        hits = [
            j
            for j in available
            if abs(dst[j].stats[0] - vol) < 0.001
            and np.linalg.norm(expected - dst[j].center) < 0.11
        ]
        if len(hits) == 1:
            j = hits[0]
            main["pairs"].append([sid, j])
            available.remove(j)
            changes.append(
                dict(
                    id=row["id"],
                    source_index=sid,
                    target=j,
                    reason="Different revision at a shared component datum",
                )
            )
    blanks = {}
    for j in sorted(available):
        if spec := cylinder(dst[j]) or turned(dst[j]) or prism(dst[j]):
            blanks[str(j)] = spec
            available.remove(j)
    return dict(
        id=kit["id"],
        revision=kit["revision"],
        source_sha256=h,
        original_bounds_mm=target["bounds"],
        free_faces=target["free_faces"],
        targets=[describe(t) for t in dst],
        occurrences=occurrences,
        revision_changes=changes,
        cylinders=blanks,
        unmapped=sorted(available),
        unregistered_bom=dict(Counter(missing)),
        manufacturing_released=False,
    )


def batch(root, measurements, output, ids):
    import json

    from hksop_language.core import check

    sources = json.loads((root / "assemblies/sources.json").read_text())
    kits = json.loads((root / "library.json").read_text())["records"]
    index = {r["id"]: r for r in kits if r["type"] == "kit" and "planning_model" in r["geometry"]}
    check(set(ids) <= index.keys(), "Unknown planning model")
    supplements = json.loads((root / "assemblies/inclusions.json").read_text())
    output.mkdir()
    for key in ids or sorted(index):
        report = register(index[key], measurements, sources, supplements.get(key, []))
        (output / (key + ".json")).write_text(json.dumps(report, allow_nan=False, indent=1) + "\n")
        print(
            key, len(report["targets"]), len(report["unmapped"]), report["free_faces"], flush=True
        )


def turned(s):
    """Recognise a nominal two-diameter shoulder by cap, side area and first moments."""
    if len(s.faces) != 5 or len(s.points) != 4:
        return None
    for a in s.faces:
        for b in s.faces:
            if a[0] <= b[0] or b[0] <= 0:
                continue
            p, q = a[1:], b[1:]
            length = np.linalg.norm(q - p)
            if length < 1.0e-5:
                continue
            r, t = np.sqrt(a[0] / pi), np.sqrt(b[0] / pi)
            z = (s.stats[0] - b[0] * length) / (a[0] - b[0])
            if not 1.0e-4 < z < length - 1.0e-4:
                continue
            d = (q - p) / length
            expect = [
                [a[0] - b[0], *(p + z * d)],
                [2 * pi * r * z, *(p + z * d / 2)],
                [2 * pi * t * (length - z), *(p + (length + z) * d / 2)],
            ]
            if all(np.any(np.max(np.abs(s.faces - x), axis=1) < 2.0e-5) for x in expect):
                return dict(
                    radius_mm=round(float(r), 7),
                    length_mm=round(float(z), 7),
                    base=p.tolist(),
                    axis=d.round(11).tolist(),
                    stem_radius_mm=round(float(t), 7),
                    total_mm=round(float(length), 7),
                )


def prism(s):
    if len(s.faces) != 5 or len(s.points) != 6:
        return None
    for i, a in enumerate(s.faces):
        for b in s.faces[i + 1 :]:
            h = b[1:] - a[1:]
            if abs(b[0] - a[0]) > 1.0e-5 or abs(np.linalg.norm(h) * a[0] - s.stats[0]) > 1.0e-4:
                continue
            pts = [v for v in s.points if np.min(np.linalg.norm(s.points - v - h, axis=1)) < 1.0e-6]
            if len(pts) != 3:
                continue
            t = np.cross(pts[1] - pts[0], pts[2] - pts[0])
            if abs(np.linalg.norm(t) * 0.5 - a[0]) < 1.0e-6:
                return dict(triangle_mm=[v.tolist() for v in pts], vector_mm=h.tolist())
