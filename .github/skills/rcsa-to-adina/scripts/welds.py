"""Fillet welds between non-coplanar plates as shell strips + interface springs (shared by the families).

A strip of shell runs from the part edge (tag 0, existing geometry of the welded part) to a second root line
(tag 1) coincident with the member line; SPRING LINES-EDGES join the root to the member in global X/Y/Z (output)
plus soft rotational springs (the strip root nodes are 6-DOF). The welded part and the strips must be meshed with
ncoincide="DOMAIN" so they keep their own root nodes. Spring groups: gid0 + 4 i + (0, 1, 2) = X/Y/Z, + 3 rotations.
"""
from aui import cells

WELD_GID0 = 20


class Welds:
    def __init__(self, m, mesh, strip_group, gid0=WELD_GID0):
        self.m, self.h, self.strip_group, self.gid0 = m, mesh, strip_group, gid0
        self.items = []
        self.throats = {}

    def nd(self, a, b):
        ln = sum((u - v) ** 2 for u, v in zip(a, b)) ** 0.5
        return max(2, 2 * int(round(ln / (2.0 * self.h))))

    def strip(self, name, edge, root):
        """edge: points along the part edge; root: matching points on the member line (same count)."""
        pairs = []
        for (p0, p1), (r0, r1) in zip(cells(edge), cells(root)):
            n = self.nd(r0, r1)
            self.m.line(p0, p1, n, 0)
            pairs.append((self.m.line(r0, r1, n, 0), self.m.line(r0, r1, n, 1)))
            self.m.surf([p0 + (0,), p1 + (0,), r1 + (1,), r0 + (1,)], self.strip_group, mapped=True)
        self.items.append((name, pairs))

    def direct(self, name, root, throat=None):
        """Edge of a plate ending on a member mid-surface (T-joint): the plate edge uses tag-1 points (give the plate
        corners on that edge tag 1); springs join it to the member line (tag 0) along `root`.
        throat: total effective throat (in, e.g. 2 x 0.707 w for fillets both sides) for the weld stresses."""
        pairs = []
        for r0, r1 in cells(root):
            n = self.nd(r0, r1)
            pairs.append((self.m.line(r0, r1, n, 0), self.m.line(r0, r1, n, 1)))
        self.items.append((name, pairs))
        if throat:
            self.throats[name] = throat

    @property
    def names(self):
        return [n for n, _ in self.items]

    def emit(self, k_weld, k_rot, nk=5, pset=5, pset_rot=6):
        m = self.m
        # Linear-symmetric curve: linear spring groups give no ELASTIC_FORCE output.
        m.nonlinear_k(nk, [(-1.0, -k_weld), (0.0, 0.0), (1.0, k_weld)])
        m.propertyset(pset, nk=nk)
        m.propertyset(pset_rot, k=k_rot)
        for i, (_, pairs) in enumerate(self.items):
            g0 = self.gid0 + 4 * i
            for dof in (1, 2, 3):
                m.spring_group(g0 + dof - 1, pset)
                m.spring_lines(g0 + dof - 1, [(j, a, dof, b, dof, pset) for j, (a, b) in enumerate(pairs, start=1)])
            m.spring_group(g0 + 3, pset_rot)
            m.spring_lines(g0 + 3, [(3 * j + k + 1, a, r, b, r, pset_rot) for j, (a, b) in enumerate(pairs)
                                    for k, r in enumerate((4, 5, 6))])

    def info(self):
        return [dict({"name": n, "groups": [self.gid0 + 4 * i + k for k in range(4)]},
                     **({"throat": round(self.throats[n], 4)} if n in self.throats else {}))
                for i, n in enumerate(self.names)]


def plo_lines(names, gid0=WELD_GID0):
    return ["ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE X-COORDINATE Y-COORDINATE Z-COORDINATE"
            % (gid0 + 4 * i + k) for i in range(len(names)) for k in range(3)]


def forces(pls, names, gid0=WELD_GID0, throats=None):
    """Per weld: force on the member (sum, global X/Y/Z), length, peak / interior peak / mean resultant per inch
    (node force / tributary length along the weld), the profile along the weld [position, fX, fY, fZ, f] kip/in and,
    when the weld has a throat, the same values as stresses on the throat (ksi)."""
    import re
    rows = {}
    zone = None
    for s in pls.splitlines():
        m = re.search(r"(?:Listing for|Scanning for maximum in) zone EG(\d+)", s)
        if m:
            zone = int(m.group(1))
            continue
        m = re.match(r"\s*Int point 1" + r"\s+(-?\d\.\d+E[+-]\d+)" * 4, s)
        if m and zone is not None and gid0 <= zone < gid0 + 4 * max(len(names), 1):
            i, k = divmod(zone - gid0, 4)
            f, *xyz = (float(v) for v in m.groups())
            node = rows.setdefault(i, {}).setdefault(tuple(round(c, 3) for c in xyz), [0.0, 0.0, 0.0])
            node[k] += f
    out = {}
    for i, nodes in sorted(rows.items()):
        name = names[i] if i < len(names) else "weld_%d" % i
        pts = list(nodes)
        axis = max(range(3), key=lambda a: max(p[a] for p in pts) - min(p[a] for p in pts))
        pts.sort(key=lambda p: p[axis])
        pos = [p[axis] for p in pts]
        per_in, profile = [], []
        for j, p in enumerate(pts):
            trib = ((pos[j + 1] - pos[j]) if j + 1 < len(pts) else 0.0) / 2.0 + ((pos[j] - pos[j - 1]) if j else 0.0) / 2.0
            r = sum(v * v for v in nodes[p]) ** 0.5
            per_in.append(r / trib if trib > 0 else 0.0)
            profile.append([round(pos[j], 3)] + [round(v / trib, 3) if trib > 0 else 0.0 for v in nodes[p]]
                           + [round(per_in[-1], 3)])
        length = pos[-1] - pos[0]
        out[name] = {"F": [round(sum(n[k] for n in nodes.values()), 3) for k in range(3)],
                     "length": round(length, 3), "max_kip_per_in": round(max(per_in), 3),
                     "max_interior_kip_per_in": round(max(per_in[1:-1] or per_in), 3),
                     "mean_kip_per_in": round(sum(sum(v * v for v in n) ** 0.5 for n in nodes.values())
                                              / max(length, 1e-9), 3),
                     "profile": profile}
        t = (throats or {}).get(name)
        if t:
            w = out[name]
            w.update({"throat": t, "max_stress_ksi": round(w["max_kip_per_in"] / t, 2),
                      "max_interior_stress_ksi": round(w["max_interior_kip_per_in"] / t, 2),
                      "mean_stress_ksi": round(w["mean_kip_per_in"] / t, 2)})
    return out
