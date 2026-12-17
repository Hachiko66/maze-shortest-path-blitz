import os

# Hybrid maze shortest-path solver.
# Strategy per maze, chosen by size / wall density / wall structure:
#  - no walls: Manhattan distance directly.
#  - dense walls (>=40%): cell BFS (bidirectional, or unidirectional for
#    perfect-maze-like density ~50% where it measured faster).
#  - otherwise: bucket A* (Dial buckets, LIFO tie-break) which explores
#    very few cells when the shortest path is close to Manhattan, with an
#    expansion budget; on abort, fall back to bit-parallel BFS (whole-grid
#    Python-int frontier) or cell BFS, whichever a simple cost model
#    predicts cheaper. A short probe BFS from E first catches enclosed /
#    small-component exits (no-path) that A* would explore the whole grid for.

BIT_TAB = bytes.maketrans(b"#.\nSE", b"01011")
NL_TAB = bytes.maketrans(b"\n", b"#")
GRID_TAB = bytes(0 if i in (46, 83, 69) else 3 for i in range(256))


def cell_uni(g, W, s, e):
    # g: padded bytearray, '#' = wall/visited, anything else open.
    g[s] = 35
    q = [s]
    head = 0
    d = 0
    ap = q.append
    while head < len(q):
        d += 1
        for _ in range(len(q) - head):
            p = q[head]
            head += 1
            n = p - 1
            if g[n] != 35:
                if n == e:
                    return d
                g[n] = 35
                ap(n)
            n = p + 1
            if g[n] != 35:
                if n == e:
                    return d
                g[n] = 35
                ap(n)
            n = p - W
            if g[n] != 35:
                if n == e:
                    return d
                g[n] = 35
                ap(n)
            n = p + W
            if g[n] != 35:
                if n == e:
                    return d
                g[n] = 35
                ap(n)
    return -1


def cell_bidir(maze, W, s, e):
    # Synchronized level-by-level bidirectional BFS. Meeting during an
    # expansion gives da+db exactly because levels stay in sync.
    g = bytearray(b"\x03" * W + maze.translate(GRID_TAB) + b"\x03" + b"\x03" * W)
    s += W
    e += W
    g[s] = 1
    g[e] = 2
    fa = [s]
    fb = [e]
    da = db = 0
    while fa and fb:
        da += 1
        nf = []
        ap = nf.append
        for p in fa:
            n = p - 1
            v = g[n]
            if v == 0:
                g[n] = 1
                ap(n)
            elif v == 2:
                return da + db
            n = p + 1
            v = g[n]
            if v == 0:
                g[n] = 1
                ap(n)
            elif v == 2:
                return da + db
            n = p - W
            v = g[n]
            if v == 0:
                g[n] = 1
                ap(n)
            elif v == 2:
                return da + db
            n = p + W
            v = g[n]
            if v == 0:
                g[n] = 1
                ap(n)
            elif v == 2:
                return da + db
        fa = nf
        if not fa:
            break
        db += 1
        nf = []
        ap = nf.append
        for p in fb:
            n = p - 1
            v = g[n]
            if v == 0:
                g[n] = 2
                ap(n)
            elif v == 1:
                return da + db
            n = p + 1
            v = g[n]
            if v == 0:
                g[n] = 2
                ap(n)
            elif v == 1:
                return da + db
            n = p - W
            v = g[n]
            if v == 0:
                g[n] = 2
                ap(n)
            elif v == 1:
                return da + db
            n = p + W
            v = g[n]
            if v == 0:
                g[n] = 2
                ap(n)
            elif v == 1:
                return da + db
        fb = nf
    return -1


def bitset_bfs(maze, W, s, e, M, step_cap):
    # Whole-grid bit-parallel BFS. Stride W=C+1: the newline column becomes
    # a padding wall bit, so horizontal shifts cannot wrap rows.
    L = len(maze)
    if s < L // 2:
        # Reverse so S sits at a low bit position; the frontier int then
        # starts small and grows only as the wavefront advances.
        maze = maze[::-1]
        s = L - 1 - s
        e = L - 1 - e
    U = int(maze.translate(BIT_TAB), 2)
    F = 1 << (L - 1 - s)
    U &= ~F
    T = 1 << (L - 1 - e)
    d = 0
    while F:
        F = ((F << 1) | (F >> 1) | (F << W) | (F >> W)) & U
        d += 1
        if d >= M and F & T:
            return d
        if d > step_cap:
            # Path far longer than estimated: bitset cost grows with path
            # length, so bail out to cell BFS instead of risking the cap.
            return None
        U &= ~F
    return -1


def probe_from_e(g, W, s, e, cap):
    # Limited BFS from E on the shared '#'-grid (marks 1, restored after).
    # Returns exact distance if S reached, -1 if E's component is exhausted,
    # or None if the cap was hit (component is large).
    g[e] = 1
    seen = [e]
    q = [e]
    head = 0
    d = 0
    ap = q.append
    result = None
    while head < len(q):
        d += 1
        for _ in range(len(q) - head):
            p = q[head]
            head += 1
            for n in (p - 1, p + 1, p - W, p + W):
                v = g[n]
                if v != 35 and v != 1:
                    if n == s:
                        result = d
                        head = len(q)
                        break
                    g[n] = 1
                    seen.append(n)
                    ap(n)
            if result is not None:
                break
        if result is not None or len(seen) > cap:
            break
    else:
        result = -1
    for p in seen:
        g[p] = 46
    return result


def astar(g, W, s, e, er, ec, M, budget, f_abort):
    # Bucket A*: f = g + Manhattan h; neighbours have f or f+2, so two
    # stacks suffice. LIFO within a bucket prefers larger g (depth-first
    # tie-break), which is what makes open grids near-linear. Cells may be
    # re-opened with a better g (visited-on-push is suboptimal here).
    # Returns (answer, f) with answer None on budget/f abort.
    garr = [0] * len(g)
    garr[s] = 1
    cur = [s]
    nxt = []
    f = M
    expanded = 0
    ca = cur.append
    na = nxt.append
    while cur or nxt:
        if not cur:
            cur, nxt = nxt, []
            f += 2
            if f > f_abort and expanded > 2000:
                return None, f
            ca = cur.append
            na = nxt.append
            continue
        p = cur.pop()
        gv = garr[p] - 1
        if gv < 0:
            continue
        if p == e:
            return gv, f
        garr[p] = -gv - 1
        expanded += 1
        if expanded > budget:
            return None, f
        r, c = divmod(p, W)
        ngv = gv + 2
        rl = ca if c < ec else na
        ll = ca if c > ec else na
        dl = ca if r < er else na
        ul = ca if r > er else na
        n = p + 1
        if g[n] != 35:
            old = garr[n]
            if old == 0 or (old > 0 and ngv < old):
                garr[n] = ngv
                rl(n)
        n = p - 1
        if g[n] != 35:
            old = garr[n]
            if old == 0 or (old > 0 and ngv < old):
                garr[n] = ngv
                ll(n)
        n = p + W
        if g[n] != 35:
            old = garr[n]
            if old == 0 or (old > 0 and ngv < old):
                garr[n] = ngv
                dl(n)
        n = p - W
        if g[n] != 35:
            old = garr[n]
            if old == 0 or (old > 0 and ngv < old):
                garr[n] = ngv
                ul(n)
    return -1, f


def solve(maze):
    nl = maze.find(b"\n")
    C = nl if nl >= 0 else len(maze)
    W = C + 1
    R = (len(maze) + 1) // W
    s = maze.find(b"S")
    e = maze.find(b"E")
    sr, sc = divmod(s, W)
    er, ec = divmod(e, W)
    M = abs(sr - er) + abs(sc - ec)
    if M == 1:
        return 1
    walls = maze.count(b"#")
    if walls == 0:
        return M
    N = R * C
    density = walls / N
    # Isolated S or E (all neighbours wall / off-grid) means no path.
    if (
        (sc == 0 or maze[s - 1] == 35)
        and (sc == C - 1 or maze[s + 1] == 35)
        and (sr == 0 or maze[s - W] == 35)
        and (sr == R - 1 or maze[s + W] == 35)
    ) or (
        (ec == 0 or maze[e - 1] == 35)
        and (ec == C - 1 or maze[e + 1] == 35)
        and (er == 0 or maze[e - W] == 35)
        and (er == R - 1 or maze[e + W] == 35)
    ):
        return -1
    if N < 3000:
        g = bytearray(b"#" * W + maze.translate(NL_TAB) + b"#" + b"#" * W)
        return cell_uni(g, W, s + W, e + W)
    if density >= 0.36 or (density >= 0.20 and M * M > 10 * N):
        # Dense, or elongated with many walls (A*'s near-Manhattan region is
        # huge there and it rarely finishes): go straight to cell BFS.
        # Perfect-maze density with S/E far apart in grid terms: unidirectional
        # BFS measured faster (bidirectional visits fewer cells but pays more
        # per cell). Shorter Manhattan relative to size favours bidirectional.
        if 0.46 <= density <= 0.54 and M * M >= 2.5 * N:
            g = bytearray(b"#" * W + maze.translate(NL_TAB) + b"#" + b"#" * W)
            return cell_uni(g, W, s + W, e + W)
        return cell_bidir(maze, W, s, e)
    # Structured walls (long runs: serpentines, small rooms) at moderate
    # density make A* explore a large f<L region and bitset BFS pay per
    # path step; cell BFS is the measured winner there.
    structured = maze.count(b"##") > 0.22 * walls
    if structured and density >= 0.15:
        return cell_bidir(maze, W, s, e)
    g = bytearray(b"#" * W + maze.translate(NL_TAB) + b"#" + b"#" * W)
    ps, pe = s + W, e + W
    cap = min(2000, max(400, N // 100))
    probed = probe_from_e(g, W, ps, pe, cap)
    if probed is not None:
        return probed
    # Remaining structured cases (wall lines, large rooms) still get only a
    # small A* budget before the bitset/cell fallback.
    if structured:
        budget = 2 * M + 1000
    elif density >= 0.30:
        budget = 8 * M + 2000
    else:
        budget = 16 * M + 2000
    if density >= 0.20 and M * M > 6 * N:
        # Elongated maze with many walls: A*'s f<M region is huge and it
        # rarely finishes; cap the wasted work before the fallback.
        budget = min(budget, 3 * M + 1000)
    ans, f = astar(g, W, ps, pe, er + 1, ec, M, budget, M + max(512, M))
    if ans is not None:
        return ans
    # Fallback cost model: bitset time ~ steps * N, cell time ~ open cells.
    # steps is at least the f A* reached; bias toward cell BFS (bounded by
    # open cells) because the true step count can far exceed that bound.
    steps = f if f > M else M
    if density < 0.35 and steps * N < 1400 * (N - walls):
        ans = bitset_bfs(maze, W, s, e, M, 3500 * (N - walls) // N + 500)
        if ans is not None:
            return ans
    return cell_bidir(maze, W, s, e)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = None
    for fn in os.listdir(in_dir):
        if fn.endswith(".in"):
            name = fn
            break
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = [str(solve(m)) for m in data.rstrip(b"\n").split(b"\n\n")]
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
