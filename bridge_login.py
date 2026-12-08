"""Save an airOS login locally using Windows user-scoped DPAPI."""

import ctypes
from ctypes import wintypes
import json
import os
from pathlib import Path


class Blob(ctypes.Structure):
    _fields_ = [("length", wintypes.DWORD), ("data", ctypes.POINTER(ctypes.c_ubyte))]


def protect(data, decrypt=False):
    if os.name != "nt":
        raise RuntimeError("Saved airOS logins require Windows")
    buffer = (ctypes.c_ubyte * len(data)).from_buffer_copy(data)
    source, result = Blob(len(data), buffer), Blob()
    api = ctypes.WinDLL("crypt32", use_last_error=True)
    transform = api.CryptUnprotectData if decrypt else api.CryptProtectData
    blob = ctypes.POINTER(Blob)
    transform.argtypes = [blob, ctypes.c_void_p, blob, ctypes.c_void_p, ctypes.c_void_p,
                          wintypes.DWORD, blob]
    transform.restype = wintypes.BOOL
    kernel = ctypes.WinDLL("kernel32")
    kernel.LocalFree.argtypes = [ctypes.c_void_p]
    kernel.LocalFree.restype = ctypes.c_void_p
    try:
        if not transform(ctypes.byref(source), None, None, None, None, 1, ctypes.byref(result)):
            raise ctypes.WinError(ctypes.get_last_error())
        return ctypes.string_at(result.data, result.length)
    finally:
        ctypes.memset(buffer, 0, len(data))
        if result.data:
            ctypes.memset(result.data, 0, result.length)
            kernel.LocalFree(result.data)


def profile_path(ap):
    return Path(os.environ["LOCALAPPDATA"]) / "LiteBeamAlignment" / f"{ap}.dpapi"


def save_login(ap, fingerprint, username, password):
    profile = dict(fingerprint=fingerprint, username=username, password=password)
    path = profile_path(ap)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_bytes(protect(json.dumps(profile).encode("utf-8")))
    temporary.replace(path)


def load_login(ap):
    path = profile_path(ap)
    if path.is_file():
        return json.loads(protect(path.read_bytes(), decrypt=True))
    return None
