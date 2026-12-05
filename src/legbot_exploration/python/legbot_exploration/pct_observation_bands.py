"""Local boundary sections and observation bands over measured map nodes.

This is candidate geometry only. It never creates support or changes frontier
identity; parking, sensor visibility and native route checks remain mandatory.
"""
import math
import numpy as np
from scipy.spatial import cKDTree


def boundary_sections(index, members):
    """Trace physical XY boundaries, splitting at branches, turns and length.

    Suppress diagonal graph shortcuts when an orthogonal boundary cell exists.
    Slice aliases share one physical node here, but retain their original task.
    """
    s = index.map.settings
    nodes = {}
    for key in sorted(members):
        nodes.setdefault(key[1:3], key)
    neighbors = {}
    for xy, key in nodes.items():
        adjacent = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                other = xy[0]+dx, xy[1]+dy
                if not (dx or dy) or other not in nodes:
                    continue
                if dx and dy and ((xy[0]+dx, xy[1]) in nodes or (xy[0], xy[1]+dy) in nodes):
                    continue
                if abs(index.nodes[key].height-index.nodes[nodes[other]].height) <= s.step_max:
                    adjacent.append(other)
        neighbors[xy] = sorted(adjacent)
    remaining = set(nodes)
    sections = []
    # Endpoints/branches first; the remaining components may be closed loops.
    starts = sorted(nodes, key=lambda xy: (len(neighbors[xy]) == 2, xy))
    for start in starts:
        if start not in remaining:
            continue
        path, length, last_direction = [], 0., None
        at = start
        while at in remaining:
            remaining.remove(at)
            path.append(at)
            options = [p for p in neighbors[at] if p in remaining]
            if len(options) != 1:
                break
            nxt = options[0]
            delta = np.subtract(nxt, at).astype(float)
            step = float(np.linalg.norm(delta))*s.resolution
            direction = delta/np.linalg.norm(delta)
            if length+step > s.floor_band_section_length:
                break
            if last_direction is not None and float(direction@last_direction) < math.cos(s.floor_band_turn_angle):
                break
            if len(neighbors[nxt]) > 2:
                break
            length += step
            last_direction = direction
            at = nxt
        xyz = np.asarray([(s.origin_x+x*s.resolution, s.origin_y+y*s.resolution,
                           index.nodes[nodes[x, y]].height) for x, y in path])
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1))]
        middle = int(np.argmin(abs(arc-arc[-1]/2)))
        sections.append(dict(keys=tuple(nodes[p] for p in path), xyz=xyz,
                             arc=arc, center=xyz[middle], length=float(arc[-1])))
    return sections


def observation_bands(index, members, candidates, base, tolerance):
    """Return all eligible measured nodes in center-distance order.

    Coarse line/lateral bins identify representatives; intervening grid nodes
    remain eligible as refinement. Sorting their exact lower bounds together
    prevents a coarse sample hiding a closer feasible station. KD queries and
    reductions are batched; no dense map or map-sized distance field is made.
    """
    s = index.map.settings
    reserve = tolerance+s.resolution/math.sqrt(2.)
    lower = s.floor_band_min_distance+reserve
    # The actual sensor transform/FOV and 3-D range are checked by visibility.
    upper = min(index.radius, s.ground_lidar_max_range)-reserve
    if upper < lower or not len(candidates):
        return [], {}, dict(sections=0, candidates=0, offsets=[])
    offsets = np.linspace(lower, upper, s.floor_band_count)
    sections = boundary_sections(index, members)
    if base is not None:
        sections.sort(key=lambda row: (float(np.min(np.linalg.norm(row['xyz'][:, :2]-base[:2], axis=1))),
                                      tuple(row['center'])))
    # A candidate is owned by its nearest height-compatible boundary point.
    # All aliases are represented by the same physical XY location.
    keys = [key for section in sections for key in section['keys']]
    xyz = np.vstack([section['xyz'] for section in sections]) if sections else np.empty((0, 3))
    owners = np.concatenate([np.full(len(row['keys']), n, dtype=int) for n, row in enumerate(sections)]) if sections else []
    arc = np.concatenate([row['arc'] for row in sections]) if sections else []
    if not len(xyz):
        return [], {}, dict(sections=0, candidates=0, offsets=offsets.tolist())
    # Restrict each local neighbor query by the actual support height. Small
    # bounded batches avoid one spatial tree per distinct noisy ground height.
    best_distance = np.full(len(candidates), np.inf)
    nearest = np.full(len(candidates), -1, dtype=int)
    tree = cKDTree(xyz[:, :2])
    for start in range(0, len(candidates), 256):
        batch = candidates[start:start+256]
        nearby = tree.query_ball_point(batch[:, :2], upper+1e-8)
        for offset, rows in enumerate(nearby):
            rows = np.asarray(rows, dtype=int)
            rows = rows[abs(xyz[rows, 2]-batch[offset, 2]) <= s.step_max+1e-8]
            if not len(rows):
                continue
            distances = np.linalg.norm(xyz[rows, :2]-batch[offset, :2], axis=1)
            best = int(np.argmin(distances))
            best_distance[start+offset] = distances[best]
            nearest[start+offset] = rows[best]
    eligible = np.flatnonzero((best_distance >= lower-1e-8) & (best_distance <= upper+1e-8))
    records, representatives = [], {}
    for at in eligible:
        n = nearest[at]
        key = keys[n]
        delta = candidates[at, :2]-xyz[n, :2]
        sources = index.nodes[key].sources
        # Retain only the observed side(s) indicated by real support references.
        # Opposing sources legitimately allow both sides; do not average them away.
        if sources and not any(float(delta@np.subtract(source[:2], key[1:3])) > 0. for source in sources):
            continue
        owner = int(owners[n])
        pose = tuple(map(float, candidates[at, :3]))
        distance = float(np.linalg.norm(candidates[at, :2]-sections[owner]['center'][:2]))
        line = int(np.argmin(abs(offsets-best_distance[at])))
        lateral = round(float(arc[n])/s.floor_band_sample_spacing)
        rank = (owner, distance, float(candidates[at, 4]), -float(candidates[at, 5]), pose)
        bucket = owner, line, lateral
        if bucket not in representatives or rank < representatives[bucket][0]:
            representatives[bucket] = rank, pose
        records.append((rank, pose, (owner, distance)))
    coarse = {record[1] for record in representatives.values()}
    records.sort(key=lambda record: (record[0][:2], record[1] not in coarse, record[0][2:]))
    scores = {pose: score for _, pose, score in records}
    return [pose for _, pose, _ in records], scores, dict(
        sections=len(sections), candidates=len(records), coarse_candidates=len(coarse),
        offsets=offsets.tolist(), centers=[row['center'].tolist() for row in sections])
