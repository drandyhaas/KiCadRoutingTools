#!/usr/bin/env python3
"""build_router.download_to writes the library to a NEW file, never over the old one in place.

macOS ties a loaded library's code signature to its file: a library written over in place (open 'wb' on the old
path keeps the old file) is killed on its next import -- exit 137, no message. build_from_source's copy removes
the old file first; the prebuilt download, the path most installs take, must not write in place either. Checks:

1. after a download over an existing library, the path names a different file (inode) with the new bytes;
2. a download that fails part way leaves the old library as it was, and no partial file beside it.

    python3 tests/test_build_router_download_new_file.py
"""
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import build_router as BR                                     # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


class _Resp(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


class _Broken(_Resp):
    def read(self, *a):
        raise OSError('connection reset')


def main():
    real = BR.urllib.request.urlopen
    with tempfile.TemporaryDirectory() as td:
        dst = os.path.join(td, 'grid_router.so')
        with open(dst, 'wb') as f:
            f.write(b'old library')
        ino = os.stat(dst).st_ino
        try:
            BR.urllib.request.urlopen = lambda *a, **k: _Resp(b'new library')
            BR.download_to('https://example.invalid/x', dst)
            st = os.stat(dst)
            expect(st.st_ino != ino and open(dst, 'rb').read() == b'new library',
                   f"the download is a new file (inode {ino} -> {st.st_ino}) holding the new bytes")
            ino2 = st.st_ino
            BR.urllib.request.urlopen = lambda *a, **k: _Broken(b'')
            try:
                BR.download_to('https://example.invalid/x', dst)
                raised = False
            except OSError:
                raised = True
            expect(raised and os.stat(dst).st_ino == ino2 and open(dst, 'rb').read() == b'new library'
                   and os.listdir(td) == ['grid_router.so'],
                   f"a failed download leaves the old library and nothing beside it ({sorted(os.listdir(td))})")
        finally:
            BR.urllib.request.urlopen = real
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: build_router downloads the library to a new file")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
