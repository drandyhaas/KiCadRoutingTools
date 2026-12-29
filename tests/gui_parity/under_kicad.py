"""Start a gate in KiCad's own Python, the one that has pcbnew and wx.

    from under_kicad import under_kicad

    def main():
        under_kicad(__file__)

Where this interpreter has both, that line does nothing. Under any other it runs
the gate again, with its arguments, in the Python that
`kicad_exact_fill.find_kicad_python` finds (KICAD_PYTHON names another), and exits
as that run did. Where there is none it exits 77, a declared SKIP, or `missing=2`
for a gate whose not having run must read as a failure. A gate that needs only one
of the two names it: `under_kicad(__file__, 'pcbnew')`.
"""
import importlib
import os
import subprocess
import sys

# wx debug builds assert on about_tab's wxEXPAND|wxALIGN_* sizer flags: harmless
# in the plugin, fatal in a headless dialog. wx reads this when it is imported.
os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

#: The python the gate was started with, for the command line's side of it.
HOST_PYTHON = os.environ.get('KRT_HOST_PYTHON') or sys.executable


def under_kicad(script, *modules, missing=77):
    modules = modules or ('pcbnew', 'wx')
    try:
        for name in modules:
            importlib.import_module(name)
        return
    except ImportError as e:
        why = e
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'py_router'))
    from kicad_exact_fill import find_kicad_python
    python = find_kicad_python()
    if python and os.path.realpath(python) != os.path.realpath(sys.executable):
        sys.exit(subprocess.run([python, '-X', 'utf8', os.path.abspath(script), *sys.argv[1:]],
                                env=dict(os.environ, KRT_HOST_PYTHON=sys.executable)).returncode)
    print(f"{'SKIP' if missing == 77 else 'NOT RUN'}: no python with {' and '.join(modules)} "
          f"was found ({why}); this gate checked nothing")
    sys.exit(missing)
