"""Which control table map a capture was recorded on, from its meta's `fw`.

`fw` is the servo's packed firmware version, semver 5.5.6 bits (protocol
sec 5.4). From 0.2.0 on, one version means one table map. Every 0.1.x
capture is as recorded: 0.1.1 alone covers captures from before and after
a field moved, so no address in such a capture may be looked up in any
descriptor. Its rows were decoded to named columns when it was captured,
and those columns are what a reader takes; its `tel_chunks`, `row` and
`poll_extra` are a note of what was armed.

A capture with no `fw`, or with one that is not a packed version, is as
recorded too.
"""

FINAL = (0, 2, 0)   # the first version on the final map


class AsRecorded(ValueError):
    """An address lookup in a capture recorded before the final map."""


def pack(major, minor, patch):
    return (major << 11) | (minor << 6) | patch


def unpack(fw):
    """(major, minor, patch) of a packed version."""
    return fw >> 11, (fw >> 6) & 0x1F, fw & 0x3F


def version(meta):
    """The capture's (major, minor, patch); None when its meta carries no
    packed version."""
    fw = meta.get("fw")
    if isinstance(fw, bool) or not isinstance(fw, int) or not 0 <= fw <= 0xFFFF:
        return None
    return unpack(fw)


def final_map(meta):
    """True when the capture was recorded on the final map: `fw` 0.2.0 or
    later."""
    v = version(meta)
    return v is not None and v >= FINAL


def require_final_map(meta, what="an address"):
    """Refuse `what`, an address lookup in the capture, unless it was
    recorded on the final map; a capture before it is read by its named
    columns only."""
    if final_map(meta):
        return
    v = version(meta)
    shown = "no packed fw" if v is None else "fw {}.{}.{}".format(*v)
    raise AsRecorded(f"{what} in a capture of {shown} is as recorded: its table map is older than "
                     "{}.{}.{}, so no descriptor places it; read its named columns".format(*FINAL))
