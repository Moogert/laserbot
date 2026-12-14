import os
import sys
import struct
import math

def inspect_ply(path: str) -> None:
    print(f"=== PLY INSPECTION: {os.path.basename(path)} ({os.path.getsize(path):,} bytes) ===")
    with open(path, "rb") as f:
        header_lines = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError("Unexpected EOF in PLY header")
            s = line.decode("ascii", errors="replace").strip()
            header_lines.append(s)
            if s == "end_header":
                break
        data_offset = f.tell()

        fmt = None
        vertex_count = 0
        face_count = 0
        in_vertex = False
        props = []
        type_map = {
            "float": ("f", 4), "float32": ("f", 4),
            "double": ("d", 8), "float64": ("d", 8),
            "uchar": ("B", 1), "uint8": ("B", 1),
            "char": ("b", 1), "int8": ("b", 1),
            "ushort": ("H", 2), "uint16": ("H", 2),
            "short": ("h", 2), "int16": ("h", 2),
            "uint": ("I", 4), "uint32": ("I", 4),
            "int": ("i", 4), "int32": ("i", 4),
        }

        for line in header_lines:
            parts = line.split()
            if not parts:
                continue
            if parts[0] == "format":
                fmt = parts[1]
            elif parts[0] == "element":
                in_vertex = (parts[1] == "vertex")
                if parts[1] == "vertex":
                    vertex_count = int(parts[2])
                elif parts[1] == "face":
                    face_count = int(parts[2])
            elif parts[0] == "property" and in_vertex and parts[1] != "list":
                t_code, t_sz = type_map[parts[1]]
                props.append((parts[2], t_code, t_sz))

        struct_fmt = "<" + "".join(p[1] for p in props)
        stride = struct.calcsize(struct_fmt)
        prop_names = [p[0] for p in props]
        print(f"  Format       : {fmt}")
        print(f"  Vertices     : {vertex_count:,} | Faces: {face_count:,}")
        print(f"  Properties   : {prop_names}")
        print(f"  Vertex Stride: {stride} bytes (alpha present: {'alpha' in prop_names})")

        if fmt != "binary_little_endian" or vertex_count == 0:
            return

        raw = f.read(vertex_count * stride)
        step = max(1, vertex_count // 20000)  # Sample up to ~20k points for fast exact stats
        idx_map = {name: i for i, name in enumerate(prop_names)}

        mins = [float("inf")] * 3
        maxs = [float("-inf")] * 3
        sums = [0.0, 0.0, 0.0]
        norm_len_sum = 0.0
        nz_neg = 0
        nz_pos = 0
        sampled = 0

        has_normals = all(k in idx_map for k in ("nx", "ny", "nz"))
        ix, iy, iz = idx_map["x"], idx_map["y"], idx_map["z"]
        inx = idx_map.get("nx", -1)
        iny = idx_map.get("ny", -1)
        inz = idx_map.get("nz", -1)

        for v_i in range(0, vertex_count, step):
            vals = struct.unpack_from(struct_fmt, raw, v_i * stride)
            x, y, z = vals[ix], vals[iy], vals[iz]
            for c, val in enumerate((x, y, z)):
                if val < mins[c]: mins[c] = val
                if val > maxs[c]: maxs[c] = val
                sums[c] += val
            if has_normals:
                nx, ny, nz = vals[inx], vals[iny], vals[inz]
                norm_len_sum += math.sqrt(nx * nx + ny * ny + nz * nz)
                if nz < 0:
                    nz_neg += 1
                elif nz > 0:
                    nz_pos += 1
            sampled += 1

        spans = [maxs[c] - mins[c] for c in range(3)]
        max_span = max(spans)
        inferred_units = "MILLIMETERS (mm) -> MUST SCALE x0.001 FOR UR12e!" if max_span > 5.0 else "METERS (m) -> UR12e READY"
        print(f"  X bounds     : [{mins[0]:.4f}, {maxs[0]:.4f}] (span={spans[0]:.4f})")
        print(f"  Y bounds     : [{mins[1]:.4f}, {maxs[1]:.4f}] (span={spans[1]:.4f})")
        print(f"  Z bounds     : [{mins[2]:.4f}, {maxs[2]:.4f}] (span={spans[2]:.4f})")
        print(f"  Centroid     : ({sums[0]/sampled:.4f}, {sums[1]/sampled:.4f}, {sums[2]/sampled:.4f})")
        print(f"  Inferred Unit: {inferred_units}")
        if has_normals:
            print(f"  Normals      : avg |n|={norm_len_sum/sampled:.4f} | nz<0: {100.0*nz_neg/sampled:.1f}% | nz>0: {100.0*nz_pos/sampled:.1f}%")
    print()

if __name__ == "__main__":
    for p in sys.argv[1:]:
        if os.path.exists(p):
            inspect_ply(p)
