def test_firmware_core_logic(fw_tests):
    """scripts/test_firmware.sh builds the host C tests and runs them all; the fixture fails if any does (it is
    skipped while the firmware sources are the same as at the last pass)."""
    assert (fw_tests / ".passed").exists()
