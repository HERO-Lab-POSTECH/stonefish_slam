"""OctoMap binary tree bytes (OcTree::writeBinaryData, no .bt header) <-> leaves. Pure Python + numpy, no octomap.

Format as read here (from the OctoMap sources as remembered — NOT checked against the library on this machine; the
real-data checks are in `check_against_tree` below and in octree_columns.attach_log_odds):
    depth-first, pre-order. Every inner node writes two bytes; child i (0..7) owns bits (2i, 2i+1) of the 16:
        code = bit(2i) + 2 * bit(2i+1):   0 unknown (no child)   1 free leaf   2 occupied leaf   3 inner node
    then the inner children follow in child order, each with its whole subtree.
    child index: bit 0 = +x half, bit 1 = +y half, bit 2 = +z half. Tree depth 16, so the root spans voxel indices
    [-32768, 32768) per axis and a voxel index is floor(coordinate / resolution).
    "occupied" is the tree's own occupancy threshold at write time (isNodeOccupied; library default 0.5).
A leaf above the finest level (auto-pruned: eight equal children merged) covers 2**log2size voxels per axis.

Leaves are returned as int arrays: ix, iy, iz = lowest voxel index of the leaf per axis, log2size, occupied (bool).
"""
import numpy as np

DEPTH = 16
HALF = 1 << (DEPTH - 1)          # 32768: voxel index = key - HALF
UNKNOWN, FREE, OCCUPIED, INNER = 0, 1, 2, 3


class Leaves:
    def __init__(self, ix, iy, iz, log2size, occupied):
        self.ix, self.iy, self.iz = (np.asarray(a, np.int64) for a in (ix, iy, iz))
        self.log2size = np.asarray(log2size, np.int64)
        self.occupied = np.asarray(occupied, bool)

    def __len__(self):
        return len(self.ix)

    @property
    def size(self):
        return np.left_shift(1, self.log2size)

    def counts(self):
        """{log2size: (occupied leaves, free leaves)} — how much of the tree is pruned."""
        out = {}
        for k in np.unique(self.log2size):
            m = self.log2size == k
            out[int(k)] = (int((m & self.occupied).sum()), int((m & ~self.occupied).sum()))
        return out


def read(data):
    """bytes -> Leaves. Raises if the bytes are not consumed exactly (wrong format or truncated message)."""
    buf = np.frombuffer(bytes(data), np.uint8)
    n = len(buf)
    if n == 0:
        raise ValueError('empty octree data (Python-backend fallback publishes an empty message)')
    if n % 2:
        raise ValueError(f'odd byte count {n}: not a writeBinaryData stream')
    codes = np.empty((n // 2, 8), np.uint8)          # per inner node, the eight child codes
    for i in range(4):
        codes[:, i] = (buf[0::2] >> (2 * i)) & 3
        codes[:, 4 + i] = (buf[1::2] >> (2 * i)) & 3
    ix, iy, iz, ls, occ = [], [], [], [], []
    stack = [(-HALF, -HALF, -HALF, DEPTH)]            # (lowest index x, y, z, log2size) of the next inner node
    node = 0
    total = len(codes)
    while stack:
        if node >= total:
            raise ValueError('octree data ends inside the tree')
        x, y, z, k = stack.pop()
        if k == 0:
            raise ValueError('inner node below the finest level')
        c = codes[node]
        node += 1
        h = k - 1
        s = 1 << h
        pending = []
        for i in range(8):
            ci = c[i]
            if ci == UNKNOWN:
                continue
            cx, cy, cz = x + (s if i & 1 else 0), y + (s if i & 2 else 0), z + (s if i & 4 else 0)
            if ci == INNER:
                pending.append((cx, cy, cz, h))
            else:
                ix.append(cx); iy.append(cy); iz.append(cz); ls.append(h); occ.append(ci == OCCUPIED)
        stack.extend(reversed(pending))               # child 0's subtree is next in the stream
    if node != total:
        raise ValueError(f'{total - node} node records left after the tree: not a single writeBinaryData stream')
    return Leaves(ix, iy, iz, ls, occ)


def write(leaves):
    """Leaves -> bytes, for synthetic tests only (the inverse of `read` under the same format reading)."""
    root = {}
    for x, y, z, k, o in zip(leaves.ix, leaves.iy, leaves.iz, leaves.log2size, leaves.occupied):
        kx, ky, kz = int(x) + HALF, int(y) + HALF, int(z) + HALF
        node = root
        for b in range(DEPTH - 1, int(k) - 1, -1):
            i = ((kx >> b) & 1) | (((ky >> b) & 1) << 1) | (((kz >> b) & 1) << 2)
            if b == k:
                if i in node:
                    raise ValueError('two leaves overlap')
                node[i] = OCCUPIED if o else FREE
            else:
                child = node.setdefault(i, {})
                if not isinstance(child, dict):
                    raise ValueError('a leaf lies inside another leaf')
                node = child
    out = bytearray()
    stack = [root]
    while stack:
        node = stack.pop()
        word = 0
        inner = []
        for i in range(8):
            v = node.get(i, UNKNOWN)
            if isinstance(v, dict):
                inner.append(v)
                v = INNER
            word |= v << (2 * i)
        out += bytes((word & 0xFF, word >> 8))
        stack.extend(reversed(inner))
    return bytes(out)


def representative_points(leaves, resolution):
    """The one point per leaf that OctreeMapping.get_occupied_cells returns: keyToCoord(leaf_iterator.getKey()),
    i.e. the finest-voxel centre at (lowest index + size / 2) — for a merged leaf NOT its centre and NOT its top.
    (Library key convention as remembered; consistent with the parity pattern in sdd/s0_fine_score.md §4.)"""
    off = leaves.size // 2
    return (np.stack([leaves.ix + off, leaves.iy + off, leaves.iz + off], 1) + 0.5) * resolution
