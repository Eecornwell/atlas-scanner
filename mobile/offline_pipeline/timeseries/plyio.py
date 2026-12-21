"""Minimal PLY reader/writer for 3DGS splats and xyz/rgb point clouds."""
import numpy as np

_TYPES = {
    "float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8",
    "uchar": "u1", "uint8": "u1", "char": "i1", "int8": "i1",
    "ushort": "<u2", "uint16": "<u2", "short": "<i2", "int16": "<i2",
    "uint": "<u4", "uint32": "<u4", "int": "<i4", "int32": "<i4",
}


def read_header(path):
    with open(path, "rb") as f:
        lines = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"{path}: no end_header")
            s = line.decode("ascii").strip()
            lines.append(s)
            if s == "end_header":
                return lines, f.tell()


def read_ply(path):
    """Return (structured array of the vertex element, format string)."""
    lines, offset = read_header(path)
    fmt = next(l.split()[1] for l in lines if l.startswith("format"))
    count, props, in_vertex = 0, [], False
    for l in lines:
        p = l.split()
        if p[0] == "element":
            in_vertex = p[1] == "vertex"
            if in_vertex:
                count = int(p[2])
        elif p[0] == "property" and in_vertex:
            if p[1] == "list":
                raise ValueError("list properties not supported in vertex element")
            props.append((p[2], _TYPES[p[1]]))
    dtype = np.dtype(props)
    if fmt == "binary_little_endian":
        data = np.fromfile(path, dtype=dtype, count=count, offset=offset)
    elif fmt == "ascii":
        with open(path, "rb") as f:
            f.seek(offset)
            raw = np.loadtxt(f, max_rows=count, dtype=np.float64)
        data = np.empty(count, dtype=dtype)
        for i, (name, _) in enumerate(props):
            data[name] = raw[:, i]
    else:
        raise ValueError(f"unsupported PLY format {fmt}")
    return data, fmt


def write_ply(path, data):
    """Write a structured array as binary little-endian PLY."""
    from numpy.lib import recfunctions as rfn
    data = rfn.repack_fields(data)  # field subsets keep the full record size (padding) otherwise
    names = {v: k for k, v in _TYPES.items() if k in ("float", "double", "uchar", "char", "ushort", "short", "uint", "int")}
    header = ["ply", "format binary_little_endian 1.0", f"element vertex {len(data)}"]
    for name in data.dtype.names:
        t = data.dtype[name].str.replace("|", "").replace("=", "<")
        if not t.startswith("<") and t not in ("u1", "i1"):
            t = "<" + t[1:]
        header.append(f"property {names[t]} {name}")
    header.append("end_header")
    with open(path, "wb") as f:
        f.write(("\n".join(header) + "\n").encode("ascii"))
        data.astype(data.dtype.newbyteorder("<")).tofile(f)


def xyz(data):
    return np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)
