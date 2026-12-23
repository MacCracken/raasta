"""1.1.0's binary navmesh formats, written and read from their layout (mesh.rs and mesh3d.rs `to_bytes` / `from_bytes`; D7,
ADR 009). A mesh is a list of polygons (id, [vertex], [neighbor], cost, layer), each float the four bytes it is stored as, so
a NaN keeps its payload. Little-endian throughout:

    RNAV  version (1 or 2)  count   { id  vertex count  (x y)*    neighbor count  id*  cost  layer (version 2 only) }*
    RNV3  version (1)       count   { id  vertex count  (x y z)*  neighbor count  id*  cost }*
"""
import struct

FORMATS = {b"RNAV": (2, (1, 2)), b"RNV3": (3, (1,))}                    # coordinates a vertex, versions read


def u32(v):
    return struct.pack("<I", v)


def write(magic, version, mesh):
    out = [magic, u32(version), u32(len(mesh))]
    for pid, verts, neighbors, cost, layer in mesh:
        out += [u32(pid), u32(len(verts))] + [c for v in verts for c in v] + [u32(len(neighbors))] + [u32(n) for n in neighbors]
        out += [cost] + ([u32(layer)] if magic == b"RNAV" and version == 2 else [])
    return b"".join(out)


def read(data):
    """(magic, mesh), or None where 1.1.0's from_bytes gives None. Bytes after the last polygon are ignored, as there."""
    magic = data[:4]
    if len(data) < 8 or magic not in FORMATS:
        return None
    dim, versions = FORMATS[magic]
    at = 4

    def word():
        nonlocal at
        if at + 4 > len(data):
            raise EOFError
        at += 4
        return data[at - 4:at]

    def count(size):
        n = struct.unpack("<I", word())[0]
        if n > (len(data) - at) // size:                                # checked before anything is allocated
            raise EOFError
        return n

    try:
        version = struct.unpack("<I", word())[0]
        if version not in versions:
            return None
        layered = magic == b"RNAV" and version == 2
        mesh = []
        for _ in range(count(20 if layered else 16)):
            pid = struct.unpack("<I", word())[0]
            verts = [[word() for _ in range(dim)] for _ in range(count(4 * dim))]
            neighbors = [struct.unpack("<I", word())[0] for _ in range(count(4))]
            cost = word()
            mesh.append((pid, verts, neighbors, cost, struct.unpack("<I", word())[0] if layered else 0))
    except EOFError:
        return None
    return magic, mesh


def rewrite(data):
    """What reading `data` and writing it again gives, or None: RNAV version 1 comes back as version 2, with layer 0."""
    got = read(data)
    return got and write(got[0], 2 if got[0] == b"RNAV" else 1, got[1])
