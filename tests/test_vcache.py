"""tools/vcache.py: a generator reruns only when its command or an input changed."""
import vcache

SCRIPT = """import sys, pathlib
out = pathlib.Path(sys.argv[1])
runs = out.with_name("runs")
runs.write_text(str(int(runs.read_text()) + 1 if runs.exists() else 1))
out.write_text(" ".join(sys.argv[2:]))
"""


def test_reruns_only_on_a_changed_command_or_input(tmp_path):
    gen, out, inp, runs = tmp_path / "gen.py", tmp_path / "out.txt", tmp_path / "input.txt", tmp_path / "runs"
    gen.write_text(SCRIPT)
    inp.write_text("a")
    count = lambda: int(runs.read_text())                     # noqa: E731
    vcache.run_cached(out, [gen, out, "x"], [inp])
    vcache.run_cached(out, [gen, out, "x"], [inp])
    assert count() == 1 and out.read_text() == "x"            # the same: not run again
    inp.write_text("b")
    vcache.run_cached(out, [gen, out, "x"], [inp])
    assert count() == 2                                       # an input changed
    vcache.run_cached(out, [gen, out, "y"], [inp])
    assert count() == 3 and out.read_text() == "y"            # the command changed
    out.unlink()
    vcache.run_cached(out, [gen, out, "y"], [inp])
    assert count() == 4                                       # the output is gone
    vcache.run_cached(out, [gen, out, "y"], [inp], also=[tmp_path / "missing"])
    assert count() == 5                                       # a file it also writes is missing


def test_a_failed_run_is_not_cached(tmp_path):
    gen, out = tmp_path / "gen.py", tmp_path / "out.txt"
    gen.write_text("import sys, pathlib\npathlib.Path(sys.argv[1]).write_text('half')\nsys.exit(1)\n")
    try:
        vcache.run_cached(out, [gen, out])
    except Exception:
        pass
    assert not out.with_name(out.name + ".key").exists()
    gen.write_text("import sys, pathlib\npathlib.Path(sys.argv[1]).write_text('whole')\n")
    vcache.run_cached(out, [gen, out])
    assert out.read_text() == "whole"
