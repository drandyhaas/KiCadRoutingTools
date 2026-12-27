"""
KiCad Routing Tools - keep macOS from App-Napping KiCad while a long job runs.

macOS throttles an app whose windows are not visible (App Nap): its threads
run at a fraction of their speed. A tab's engine runs on a worker thread in
KiCad's own process, so a long fanout or route the user leaves running behind
another app ran at the napped pace. Measured on a 76-pin QFN lattice bench in
KiCad's python 3.9, identical copper every time: the engine alone 44 s; on a
worker thread under a running wx MainLoop whose window is not visible 113 s;
the same with an activity held 45 s.

`awake(reason)` holds an NSProcessInfo activity (NSActivityUserInitiated: no
App Nap, and no idle system sleep while it lasts) for the life of a `with`
block; `begin` / `end` are the same for a job that starts in one handler and
ends in another (a tab's worker, a child process, a plan). macOS only: a no-op
elsewhere, and wherever the Objective-C runtime cannot be reached -- nothing
here raises into KiCad, and a failure is said once.

wx-free: ctypes into libobjc, no PyObjC (KiCad's python has none).
"""

import sys
import threading

#: The activity's options: NSActivityUserInitiated (NSActivityUserInitiatedAllowingIdleSystemSleep 0x00FFFFFF |
#: NSActivityIdleSystemSleepDisabled 1 << 20).
USER_INITIATED = 0x00FFFFFF | (1 << 20)

#: Activities this process holds now (begin less end).
ACTIVE = 0

_LOCK = threading.Lock()
_RT = None              # (objc library, msg) once loaded; False where it cannot be
_SAID = [False]


def _say(what):
    if not _SAID[0]:
        _SAID[0] = True
        try:
            print(f"(App Nap: {what}; long runs may be throttled while KiCad is not visible)")
        except Exception:                                   # noqa: BLE001
            pass


def _objc_rt():
    """(objc, msg) -- msg(obj, selector, *args, argtypes=(), restype=c_void_p) -- or None off macOS or where the
    runtime cannot be loaded (said once)."""
    global _RT
    if _RT is not None:
        return _RT or None
    if sys.platform != 'darwin':
        _RT = False
        return None
    try:
        import ctypes
        import ctypes.util
        objc = ctypes.cdll.LoadLibrary(ctypes.util.find_library('objc'))
        ctypes.cdll.LoadLibrary(ctypes.util.find_library('Foundation'))
        objc.objc_getClass.restype = ctypes.c_void_p
        objc.objc_getClass.argtypes = [ctypes.c_char_p]
        objc.sel_registerName.restype = ctypes.c_void_p
        objc.sel_registerName.argtypes = [ctypes.c_char_p]
        # (one prototype of objc_msgSend per call shape: a shared function object retyped per call is not
        # thread-safe)
        protos = {}

        def msg(obj, sel, *args, argtypes=(), restype=ctypes.c_void_p):
            key = (tuple(argtypes), restype)
            f = protos.get(key)
            if f is None:
                f = ctypes.CFUNCTYPE(restype, ctypes.c_void_p, ctypes.c_void_p, *argtypes)(
                    ctypes.cast(objc.objc_msgSend, ctypes.c_void_p).value)
                protos[key] = f
            return f(obj, objc.sel_registerName(sel), *args)
        _RT = (objc, msg)
    except Exception as e:                                  # noqa: BLE001
        _RT = False
        _say(f"the Objective-C runtime could not be loaded ({type(e).__name__}: {e})")
        return None
    return _RT


def begin(reason='KiCad Routing Tools: a long job'):
    """Hold an activity: the token for `end`, or None (not macOS, or it could not be had -- said once)."""
    global ACTIVE
    rt = _objc_rt()
    if rt is None:
        return None
    try:
        import ctypes
        objc, msg = rt
        with _LOCK:
            info = msg(objc.objc_getClass(b'NSProcessInfo'), b'processInfo')
            why = msg(objc.objc_getClass(b'NSString'), b'stringWithUTF8String:', str(reason).encode('utf-8'),
                      argtypes=[ctypes.c_char_p])
            tok = msg(info, b'beginActivityWithOptions:reason:', ctypes.c_uint64(USER_INITIATED), why,
                      argtypes=[ctypes.c_uint64, ctypes.c_void_p])
            if not tok:
                _say("the system gave no activity")
                return None
            msg(tok, b'retain')             # (it comes autoreleased: the run loop's pool would free it under us)
            ACTIVE += 1
            return tok
    except Exception as e:                                  # noqa: BLE001
        _say(f"no activity ({type(e).__name__}: {e})")
        return None


def end(token):
    """End an activity `begin` gave (None: nothing). Never raises."""
    global ACTIVE
    if not token:
        return
    rt = _objc_rt()
    if rt is None:
        return
    try:
        import ctypes
        objc, msg = rt
        with _LOCK:
            info = msg(objc.objc_getClass(b'NSProcessInfo'), b'processInfo')
            msg(info, b'endActivity:', ctypes.c_void_p(token), argtypes=[ctypes.c_void_p])
            msg(token, b'release')
            ACTIVE -= 1
    except Exception as e:                                  # noqa: BLE001
        _say(f"an activity did not end ({type(e).__name__}: {e})")


class awake:
    """``with awake(reason):`` -- an activity held for the block (begin, end in finally)."""

    def __init__(self, reason='KiCad Routing Tools: a long job'):
        self.reason, self.token = reason, None

    def __enter__(self):
        self.token = begin(self.reason)
        return self.token

    def __exit__(self, *exc):
        end(self.token)
        self.token = None
        return False


def keep_awake(reason):
    """A decorator: the function runs inside ``awake(reason)``."""
    def deco(fn):
        import functools

        @functools.wraps(fn)
        def run(*a, **k):
            with awake(reason):
                return fn(*a, **k)
        return run
    return deco


def hold(owner, reason):
    """Hold an activity on OWNER (a tab) for a job that ends in another handler: `release(owner)` ends it. A job
    started while one is held keeps the one."""
    if getattr(owner, '_app_nap_token', None) is None:
        owner._app_nap_token = begin(reason)


def release(owner):
    """End the activity `hold` put on OWNER, if any."""
    tok = getattr(owner, '_app_nap_token', None)
    owner._app_nap_token = None
    end(tok)


_PROCESS = []


def hold_for_process(reason='KiCad Routing Tools: a headless run'):
    """One activity for the rest of this process (a headless gate or plan run, which has no window to be visible).
    Idempotent."""
    if not _PROCESS:
        _PROCESS.append(begin(reason))
    return _PROCESS[0]
