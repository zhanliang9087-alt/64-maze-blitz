"""64-Maze Blitz solver: exact shortest path (4-directional) per maze.

Reads the batch from $MAKEFUN_INPUT_DIR/<id>.in (fallback /input) and
writes one answer per line to $MAKEFUN_OUTPUT_DIR/<id>.out (fallback
/output): the minimum number of steps from 'S' to 'E', or -1.

Algorithm: bidirectional breadth-first search, in two forms chosen
by maze shape.  Open mazes run bit-parallel: the whole grid is one
big integer (one bit per cell, the LF after each row a wall bit),
so a BFS level is a handful of C-speed shifts and masks, the two
frontiers alternating levels.  Large dense mazes (corridor and
perfect mazes, whose long answers would mean many bit-parallel
levels) run cell by cell over a flat copy of the maze block padded
with a wall row at each end, marking visited cells in place with
one byte mark per side and always expanding the smaller frontier,
following forced corridors in a tight walk when a frontier shrinks
to one cell; the first time an expansion touches the other side's
mark, the two depths sum to the exact distance.  Adjacent endpoints
and a boxed-in endpoint are answered directly.  Either way far
fewer cells are touched than in a one-way search, especially when
one endpoint sits in a small pocket.
"""

import os

_BITS = bytes.maketrans(b"#\n.SE", b"00111")


def _solve_bitpar(block, rows, cols, spos, epos):
    """Bidirectional bit-parallel BFS on one maze block.

    `block` holds `rows` LF-terminated lines of `cols` characters.
    Translating walls and LFs to '0' and open cells to '1' and reading
    the result as a binary number gives a mask with one bit per byte,
    stride cols+1, the LF bits acting as the right-hand wall.
    """
    stride = cols + 1
    mask = int(block.translate(_BITS), 2)
    top = rows * stride - 1
    front_a = 1 << (top - spos)
    front_b = 1 << (top - epos)
    vis_a = front_a
    vis_b = front_b
    avail_a = mask ^ front_a
    avail_b = mask ^ front_b
    depth_a = 0
    depth_b = 0
    while True:
        front_a = ((front_a << 1) | (front_a >> 1)
                   | (front_a << stride) | (front_a >> stride)) & avail_a
        depth_a += 1
        if front_a & vis_b:
            if front_a & front_b:
                return depth_a + depth_b
            return depth_a + depth_b - 1
        if not front_a:
            return -1
        vis_a |= front_a
        avail_a ^= front_a
        front_b = ((front_b << 1) | (front_b >> 1)
                   | (front_b << stride) | (front_b >> stride)) & avail_b
        depth_b += 1
        if front_b & vis_a:
            if front_b & front_a:
                return depth_a + depth_b
            return depth_a + depth_b - 1
        if not front_b:
            return -1
        vis_b |= front_b
        avail_b ^= front_b


def _walk(grid, cell, stride, own, other, depth):
    """Follow a forced corridor from a lone frontier cell.

    While `cell` (at distance `depth` from its side's endpoint) has
    exactly one unvisited open neighbour, claim it and move on, at
    most 384 steps.  Returns (cell, depth, state): state is True if a
    neighbour carries the other side's mark (the answer is then
    depth + 1 + the other side's depth), None if the corridor
    dead-ends (the endpoint's whole component is explored, so the
    maze is unreachable), and False if the walk stopped at a branch
    or at the step cap with `cell` as the new lone frontier.
    """
    # The neighbour carrying our own mark is where we came from; the
    # walk then only checks ahead and the two sides.  A lone endpoint
    # cell has no such neighbour: let normal expansion take step one.
    if grid[cell - 1] == own:
        ahead, side1, side2 = 1, -stride, stride
    elif grid[cell + 1] == own:
        ahead, side1, side2 = -1, stride, -stride
    elif grid[cell - stride] == own:
        ahead, side1, side2 = stride, 1, -1
    elif grid[cell + stride] == own:
        ahead, side1, side2 = -stride, -1, 1
    else:
        return cell, depth, False
    steps = 0
    while steps < 384:
        val = grid[cell + ahead]
        val1 = grid[cell + side1]
        val2 = grid[cell + side2]
        if val == 46 and val1 != 46 and val2 != 46:
            if val1 == other or val2 == other:
                return cell, depth, True
            depth += 1
            steps += 1
            cell += ahead
            grid[cell] = own
            continue
        if val == other or val1 == other or val2 == other:
            return cell, depth, True
        open_ahead = val == 46
        open1 = val1 == 46
        open2 = val2 == 46
        count = open_ahead + open1 + open2
        if count != 1:
            if count == 0:
                return cell, depth, None
            return cell, depth, False
        if open1:
            step = side1
            ahead, side1, side2 = side1, -ahead, ahead
        else:
            step = side2
            ahead, side1, side2 = side2, ahead, -ahead
        depth += 1
        steps += 1
        cell += step
        grid[cell] = own
    return cell, depth, False


def _solve_maze(data, off, rows, cols):
    """Shortest S->E step count for one maze block inside `data`.

    The block starts at byte offset `off` and holds `rows` lines of
    `cols` characters, each line LF-terminated.
    """
    block = data[off:off + rows * (cols + 1)]
    spos = block.find(b"S")
    epos = block.find(b"E")
    gap = spos - epos
    if gap == 1 or gap == -1 or gap == cols + 1 or gap == -cols - 1:
        return 1
    stride = cols + 1
    for pos in (spos, epos):
        if (block[pos - 1] in (35, 10) and block[pos + 1] in (35, 10)
                and (pos < stride or block[pos - stride] == 35)
                and (pos + stride >= len(block)
                     or block[pos + stride] == 35)):
            return -1
    cells = rows * cols
    walls = block.count(b"#")
    if not ((cells >= 2500 and walls * 50 >= cells * 23)
            or (cells >= 10000 and walls * 25 >= cells * 9)):
        return _solve_bitpar(block, rows, cols, spos, epos)
    grid = bytearray(b"#" * stride)
    grid += block
    grid += b"#" * stride
    start = stride + spos
    goal = stride + epos
    grid[start] = 65
    grid[goal] = 67
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    while True:
        if len(front_a) < len(front_b) or (
            len(front_a) == len(front_b) and depth_a <= depth_b
        ):
            if len(front_a) == 1:
                cell, depth_a, state = _walk(
                    grid, front_a[0], stride, 65, 67, depth_a)
                if state is True:
                    return depth_a + 1 + depth_b
                if state is None:
                    return -1
                front_a = [cell]
            depth_a += 1
            nxt = []
            append = nxt.append
            for cell in front_a:
                nb = cell - 1
                val = grid[nb]
                if val == 46:
                    grid[nb] = 65
                    append(nb)
                elif val == 67:
                    return depth_a + depth_b
                nb = cell + 1
                val = grid[nb]
                if val == 46:
                    grid[nb] = 65
                    append(nb)
                elif val == 67:
                    return depth_a + depth_b
                nb = cell - stride
                val = grid[nb]
                if val == 46:
                    grid[nb] = 65
                    append(nb)
                elif val == 67:
                    return depth_a + depth_b
                nb = cell + stride
                val = grid[nb]
                if val == 46:
                    grid[nb] = 65
                    append(nb)
                elif val == 67:
                    return depth_a + depth_b
            if not nxt:
                return -1
            front_a = nxt
        else:
            if len(front_b) == 1:
                cell, depth_b, state = _walk(
                    grid, front_b[0], stride, 67, 65, depth_b)
                if state is True:
                    return depth_a + depth_b + 1
                if state is None:
                    return -1
                front_b = [cell]
            depth_b += 1
            nxt = []
            append = nxt.append
            for cell in front_b:
                nb = cell - 1
                val = grid[nb]
                if val == 46:
                    grid[nb] = 67
                    append(nb)
                elif val == 65:
                    return depth_a + depth_b
                nb = cell + 1
                val = grid[nb]
                if val == 46:
                    grid[nb] = 67
                    append(nb)
                elif val == 65:
                    return depth_a + depth_b
                nb = cell - stride
                val = grid[nb]
                if val == 46:
                    grid[nb] = 67
                    append(nb)
                elif val == 65:
                    return depth_a + depth_b
                nb = cell + stride
                val = grid[nb]
                if val == 46:
                    grid[nb] = 67
                    append(nb)
                elif val == 65:
                    return depth_a + depth_b
            if not nxt:
                return -1
            front_b = nxt


def solve(data):
    """Answer every maze in one input batch; returns a list of ints."""
    nl = data.find(b"\n")
    total = int(data[:nl])
    pos = nl + 1
    answers = []
    for _ in range(total):
        nl = data.find(b"\n", pos)
        sp = data.find(b" ", pos, nl)
        rows = int(data[pos:sp])
        cols = int(data[sp + 1:nl])
        pos = nl + 1
        answers.append(_solve_maze(data, pos, rows, cols))
        pos += rows * (cols + 1)
    return answers


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = ""
    for entry in os.listdir(in_dir):
        if entry.endswith(".in"):
            name = entry
            break
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = solve(data)
    text = "\n".join(map(str, answers)) + "\n"
    out_name = name[:-3] + ".out" if name else "answer.out"
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write(text)


if __name__ == "__main__":
    main()
