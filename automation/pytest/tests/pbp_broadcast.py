# Copyright (c) Analog Devices, Inc. All Rights Reserved.

import secrets
import time


def _set_name(dut, name):
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        dut.write(f"pbp name {name}")
        try:
            dut.expect(f"Name: {name}", timeout=5)
            return
        except TimeoutError:
            continue
    raise AssertionError(f"board did not accept broadcast name {name}")


def test_pbp_sink_syncs_to_source(DUT1, DUT2):
    """DUT1 stays the source. DUT2 becomes the sink.

    CI flashes the same image to both boards, then runs this test.
    Console ports are the two serial services in pytest.ini. CI fills
    those from HEDUT1 and HEDUT2.
    """
    name = "PBP-" + secrets.token_hex(2)

    _set_name(DUT1, name)
    _set_name(DUT2, name)

    DUT1.write("pbp source")
    DUT1.expect("Switching to source", timeout=10)
    DUT1.expect("Mode: source", timeout=25)

    DUT2.write("pbp sink")
    DUT2.expect("Mode: sink", timeout=20)
    DUT2.expect(f'Scanning for "{name}"', timeout=10)
    DUT2.expect("Sink synced", timeout=40)
