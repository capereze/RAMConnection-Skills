"""Plain-text ADINA AUI (.in) writer for RCSA connection models (stdlib only).

Geometry is built in a LOCAL frame and rotated only when the coordinates are written.
Default rotation (to_global) puts the column along global Z (ADINA displays Z up):
    X = x_local, Y = -z_local, Z = y_local
Every command emitted here was verified with ADINA 27.00 (see references/blocks.md).
"""


def cells(vals):
    """Consecutive pairs of a sorted list of stations."""
    return list(zip(vals[:-1], vals[1:]))


def unique_sorted(vals, ndigits=4):
    return sorted({round(v, ndigits) for v in vals})


def _fmt(v):
    if isinstance(v, float):
        return repr(round(v, 9))
    return str(v)


class AuiModel:
    def __init__(self, heading, to_global=None, default_mesh=1.0, first_line=901):
        # HEADING longer than ~80 chars makes the batch AUI drop its log: keep it short.
        self.heading = heading[:78].replace("'", "")
        self.to_global = to_global or (lambda x, y, z: (x, -z, y))
        self.default_mesh = default_mesh
        self.pts = {}
        self.lines = []
        self._line_keys = {}
        self._next_line = first_line
        self.surfs = []
        self.materials = []
        self.shell_groups = {}
        self.body = []

    # ---------------- geometry (local frame) ----------------
    def p(self, x, y, z, tag=0):
        """Geometry point; tag separates coincident points that must stay distinct (e.g. contact faces)."""
        key = (round(x, 4), round(y, 4), round(z, 4), tag)
        if key not in self.pts:
            self.pts[key] = len(self.pts) + 1
        return self.pts[key]

    def line(self, a, b, ndiv=None, tag=0):
        """Straight line between two local points (deduplicated). Returns the line name."""
        pa, pb = self.p(*a, tag=tag), self.p(*b, tag=tag)
        key = tuple(sorted((pa, pb)))
        if key not in self._line_keys:
            name = self._next_line
            self._next_line += 1
            self._line_keys[key] = name
            self.lines.append((name, pa, pb, ndiv))
        return self._line_keys[key]

    def surf(self, corners, group, size=None, tag=0, mapped=False):
        """4-point surface in a shell group; size = mesh length (None = default) or (NDIV1, NDIV2) divisions.
        mapped=True gives identical node grids on matching surfaces (contact faces, bolt points).
        A corner given as (x, y, z, tag) overrides tag for that corner."""
        ids = tuple(self.p(*c[:3], tag=c[3] if len(c) > 3 else tag) for c in corners)
        name = len(self.surfs) + 1
        self.surfs.append((name, ids, group, size, mapped))
        return name

    def rect(self, plane, fixed, u, v, group, size=None, tag=0, mapped=False):
        """Grid of rectangles on a coordinate plane. plane in {'xy','xz','yz'}; u, v = station lists."""
        out = []
        for ua, ub in cells(u):
            for va, vb in cells(v):
                if plane == "xy":
                    c = [(ua, va, fixed), (ub, va, fixed), (ub, vb, fixed), (ua, vb, fixed)]
                elif plane == "xz":
                    c = [(ua, fixed, va), (ub, fixed, va), (ub, fixed, vb), (ua, fixed, vb)]
                else:
                    c = [(fixed, ua, va), (fixed, ub, va), (fixed, ub, vb), (fixed, ua, vb)]
                out.append(self.surf(c, group, size, tag, mapped))
        return out

    # ---------------- definitions ----------------
    def material_elastic(self, name, e=29000.0, nu=0.3):
        self.materials.append("MATERIAL ELASTIC NAME=%d E=%s NU=%s" % (name, _fmt(e), _fmt(nu)))

    def material_bilinear(self, name, fy, e=29000.0, nu=0.3, et=None):
        et = e / 100.0 if et is None else et
        self.materials.append("MATERIAL PLASTIC-BILINEAR NAME=%d E=%s NU=%s YIELD=%s ET=%s"
                              % (name, _fmt(e), _fmt(nu), _fmt(fy), _fmt(et)))

    def shell_group(self, gid, thickness, material=1, shelltype="6DOF", ncoincide="ALL", nodes=4):
        """Shell group. Use shelltype=None (STANDARD) for shells attached to 3-D solids.
        ncoincide="GROUP" keeps the group's nodes separate from coincident nodes of other groups (mesh it last).
        Free-form 4-node meshing needs an even number of boundary divisions per surface (else the surface is
        left unmeshed with a 'modify mesh density' warning)."""
        self.shell_groups[gid] = (thickness, material, shelltype, ncoincide, nodes)

    def add(self, *lines):
        self.body.extend(lines)

    def table(self, command, columns, rows, clear=True):
        out = [command]
        if clear:
            out.append("CLEAR")
        out.append("ENTRIES " + " ".join(columns))
        out += [" ".join(_fmt(v) for v in r) for r in rows]
        out.append("DATAEND")
        self.body.extend(out)

    # ---------------- blocks used after meshing ----------------
    def bolt_beams(self, gid, material, diameter, bolt_lines, orient=(0.0, 0.0, 1.0)):
        """B4: one BEAM element per bolt line (solid round), forces output. orient = GLOBAL vector."""
        self.add("CROSS-SECTION PIPE NAME=%d DIAMETER=%s SOLID=YES" % (gid, _fmt(diameter)),
                 "EGROUP BEAM NAME=%d MATERIAL=%d RESULTS=FORCES SECTION=%d" % (gid, material, gid))
        for ln in bolt_lines:
            self.add("GLINE NAME=%d NODES=2 NCOINCIDE=ALL GROUP=%d XO=%s YO=%s ZO=%s"
                     % (ln, gid, _fmt(orient[0]), _fmt(orient[1]), _fmt(orient[2])))

    def gpoints(self, points):
        """Node at each point, never merged with coincident nodes (spring partners of an element end)."""
        self.table("GPOINT NCOINCIDE=NO", ["point"], [(p,) for p in points], clear=False)

    def spider(self, master_point, slave_group, radius, boundary=None):
        """B4: washer-size rigid spider. Master point must NOT be a node of the slave group."""
        n = sum(1 for s in self.body if s.startswith("RIGIDLINK")) + 1
        extra = "" if boundary is None else " BOUNDARY=%s" % boundary
        self.add("RIGIDLINK NAME=%d SLAVETYPE=NEARBY MASTERTYPE=POINT MASTERNAME=%d DISTANCE=%s GROUP=%d%s"
                 % (n, master_point, _fmt(radius), slave_group, extra))

    def fix_lines(self, names, fixity="ALL"):
        self.table("FIXBOUNDARY LINES", ["NAME", "FIXITY"], [(n, fixity) for n in names], clear=False)

    def line_loads(self, loads):
        """B8: loads = [(magnitude, [line names], idirn)]; idirn 11/12/13 = global X/Y/Z."""
        rows, k = [], 0
        for i, (mag, lines, idirn) in enumerate(loads, start=1):
            self.add("LOAD LINE NAME=%d MAGNITUDE=%s" % (i, _fmt(mag)))
            for ln in lines:
                k += 1
                rows.append((k, "LINE", i, "LINE", ln, idirn))
        self.table("APPLY-LOAD", ["name", "ltype", "lname", "stype", "sname", "idirn"], rows, clear=False)

    def nonlinear_k(self, name, rows):
        """Force-displacement curve; relative displacement = (node 2 - node 1), elongation positive."""
        self.table("PROPERTY NONLINEAR-K NAME=%d" % name, ["relative-displacement", "force"], rows)

    def propertyset(self, name, k=0.0, nk=None, area=False):
        s = "PROPERTYSET NAME=%d K=%s" % (name, _fmt(k))
        s += " NONLINEAR=YES NK=%d" % nk if nk else " NONLINEAR=NO"
        if area:
            s += " PTYPE=AREA"
        self.add(s)

    def spring_group(self, gid, pset):
        self.add("EGROUP SPRING NAME=%d PROPERTYSET=%d RESULTS=STRESSES" % (gid, pset))

    def spring_points(self, gid, rows):
        """rows: (name, p1, dof1, p2, dof2, pset); p2 = 0 for a grounded spring."""
        if all(r[3] == 0 for r in rows):
            self.table("SPRING POINTS GROUP=%d" % gid, ["name", "P1", "DOF1", "P2", "PSET"],
                       [(r[0], r[1], r[2], 0, r[5]) for r in rows])
        else:
            self.table("SPRING POINTS GROUP=%d" % gid, ["name", "P1", "DOF1", "P2", "DOF2", "PSET"], rows)

    def elfaceset_group(self, name, group):
        # Raw form: the API classes emit a command the AUI rejects.
        self.add("ELFACESET NAME=%d OPTION=GROUP GROUP=%d" % (name, group))

    def spring_elfacesets(self, gid, rows):
        """rows: (name, set1, dof1, set2, dof2, pset). Relative disp = set2 - set1.
        set2 = 0 -> grounded (rows (name, set1, dof1, 0, None, pset))."""
        if all(r[3] == 0 for r in rows):
            self.table("SPRING ELFACESETS GROUP=%d" % gid, ["name", "set1", "dof1", "set2", "pset"],
                       [(r[0], r[1], r[2], 0, r[5]) for r in rows])
        else:
            self.table("SPRING ELFACESETS GROUP=%d" % gid, ["name", "set1", "dof1", "set2", "dof2", "pset"], rows)

    def spring_lines(self, gid, rows):
        """rows: (name, line1, dof1, line2, dof2, pset); springs between the nodes of two coincident lines with
        the same subdivision and orientation (relative disp = line2 - line1)."""
        self.table("SPRING LINES-EDGES GROUP=%d" % gid, ["name", "line1", "dof1", "line2", "dof2", "pset"], rows)

    def ramp(self, nsteps=1, max_factor=1.0):
        self.table("TIMEFUNCTION NAME=1", ["time", "value"], [(0.0, 0.0), (max_factor, max_factor)])
        self.table("TIMESTEP", ["nstep", "DT"], [(nsteps, max_factor / nsteps)])

    # ---------------- output ----------------
    def text(self, dat_name):
        out = ["DATABASE NEW SAVE=NO PROMPT=NO",
               "HEADING STRING='%s'" % self.heading,
               "SUBDIVIDE DEFAULT MODE=LENGTH SIZE=%s" % _fmt(self.default_mesh),
               "COORDINATES POINT", "CLEAR", "ENTRIES NAME X Y Z"]
        for (x, y, z, _), name in sorted(self.pts.items(), key=lambda kv: kv[1]):
            gx, gy, gz = self.to_global(x, y, z)
            out.append("%d %s %s %s" % (name, _fmt(gx + 0.0), _fmt(gy + 0.0), _fmt(gz + 0.0)))
        out.append("DATAEND")
        for name, a, b, ndiv in self.lines:
            out.append("LINE STRAIGHT NAME=%d P1=%d P2=%d" % (name, a, b))
            if ndiv:
                # Raw form: the API table form writes an invalid 'ENTRIES line'.
                out.append("SUBDIVIDE LINE NAME=%d MODE=DIVISIONS NDIV=%d" % (name, ndiv))
        for name, (p1, p2, p3, p4), _, _, _ in self.surfs:
            out.append("SURFACE VERTEX NAME=%d P1=%d P2=%d P3=%d P4=%d" % (name, p1, p2, p3, p4))
        for name, _, _, size, _ in self.surfs:
            if isinstance(size, tuple):
                # (NDIV1, NDIV2) = divisions along P1-P2 / P2-P3 (mapped surfaces with unequal edge lengths).
                out.append("SUBDIVIDE SURFACE NAME=%d MODE=DIVISIONS NDIV1=%d NDIV2=%d" % (name, size[0], size[1]))
            elif size and size != self.default_mesh:
                out.append("SUBDIVIDE SURFACE NAME=%d MODE=LENGTH SIZE=%s" % (name, _fmt(size)))
        out += self.materials
        # ncoincide="DOMAIN": nodes merge only among the surfaces of all DOMAIN groups (geometry domain 1).
        dom = [n for n, _, g, _, _ in self.surfs if self.shell_groups.get(g, (0, 0, 0, ""))[3] == "DOMAIN"]
        if dom:
            # Quoted type: an unquoted SURFACE row is read as the SURFACE command after the first row.
            out += ["DOMAIN NAME=1 OPTION=DIRECT", "ENTRIES type name"] + ["'SURFACE' %d" % n for n in dom] + ["DATAEND"]
        # DOMAIN groups are meshed last: earlier NCOINCIDE=ALL groups must not merge onto their nodes.
        for gid, (t, mat, st, nc, nn) in sorted(self.shell_groups.items(), key=lambda kv: (kv[1][3] == "DOMAIN", kv[0])):
            nc = "SELECTED NCDOMAIN=1" if nc == "DOMAIN" else nc
            s = "EGROUP SHELL NAME=%d MATERIAL=%d THICKNESS=%s" % (gid, mat, _fmt(t))
            out.append(s + (" SHELLTYPE=%s" % st if st else ""))
            # One GSURFACE per surface: large surface lists fail silently ("Insufficient memory").
            for name, _, g, _, mapped in self.surfs:
                if g == gid:
                    out += ["GSURFACE NODES=%d NCOINCIDE=%s GROUP=%d MESHING=%s"
                            % (nn, nc, gid, "MAPPED" if mapped else "FREE-FORM"),
                            "CLEAR", "ENTRIES surface", str(name), "DATAEND"]
        out += self.body
        out.append("ADINA FILE=%s OVERWRITE=YES" % dat_name)
        return "\n".join(out) + "\n"

    def write(self, path, dat_name):
        with open(path, "w", encoding="ascii", newline="\n") as f:
            f.write(self.text(dat_name))
