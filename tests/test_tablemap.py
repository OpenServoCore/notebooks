"""A capture's `fw` names its table map from 0.2.0 on; anything older is as
recorded, and an address lookup in it is refused."""
import pytest

from oscnb import tablemap


def test_a_packed_version_unpacks_as_the_protocol_packs_it():
    assert tablemap.unpack(66) == (0, 1, 2)
    assert tablemap.pack(0, 2, 0) == 128
    assert tablemap.unpack(tablemap.pack(3, 17, 45)) == (3, 17, 45)


@pytest.mark.parametrize("fw, final", [
    (tablemap.pack(0, 2, 0), True),
    (tablemap.pack(0, 2, 7), True),
    (tablemap.pack(0, 3, 0), True),
    (tablemap.pack(1, 0, 0), True),
    (tablemap.pack(0, 1, 63), False),
    (65, False),
    (66, False),
    (0, False),
])
def test_the_final_map_is_fw_0_2_0_or_later(fw, final):
    meta = {"model": 257, "fw": fw}
    assert tablemap.final_map(meta) is final
    if final:
        tablemap.require_final_map(meta)
    else:
        with pytest.raises(tablemap.AsRecorded, match=r"fw 0\.\d+\.\d+ is as recorded"):
            tablemap.require_final_map(meta)


@pytest.mark.parametrize("meta", [{}, {"fw": None}, {"fw": "abc123"}, {"fw": True}, {"fw": -1}, {"fw": 1 << 16}])
def test_a_capture_without_a_packed_fw_is_as_recorded(meta):
    assert tablemap.version(meta) is None and not tablemap.final_map(meta)
    with pytest.raises(tablemap.AsRecorded, match="tel_chunks in a capture of no packed fw is as recorded"):
        tablemap.require_final_map(meta, "tel_chunks")


def test_a_refusal_names_what_was_looked_up_and_the_columns_to_read_instead():
    with pytest.raises(tablemap.AsRecorded) as e:
        tablemap.require_final_map({"fw": 66}, "the row's 0x236")
    assert str(e.value) == ("the row's 0x236 in a capture of fw 0.1.2 is as recorded: its table map is older than "
                            "0.2.0, so no descriptor places it; read its named columns")
