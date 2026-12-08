"""Local airOS HTTPS login and read-only status requests."""

from contextlib import closing
from hashlib import sha256
import http.client
from http.cookies import SimpleCookie
import json
import re
import ssl
from urllib.parse import urlencode


class AirOSWeb:
    def __init__(self, address, fingerprint, username, password, source=None):
        self.address = str(address)
        self.fingerprint = fingerprint.lower().replace(":", "")
        if not re.fullmatch(r"[0-9a-f]{64}", self.fingerprint):
            raise ValueError("Supply the AP certificate's SHA-256 fingerprint")
        self.cookies = SimpleCookie()
        self.csrf = None
        self.source_address = (str(source), 0) if source else None
        self.context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        self.context.check_hostname = False
        self.context.verify_mode = ssl.CERT_NONE
        self.request("GET", "/")
        response, headers = self.request("POST", "/api/auth", urlencode({
            "username": username, "password": password,
        }))
        self.csrf = headers.get("X-CSRF-ID")
        if not isinstance(response, dict) or response.get("error") or not self.csrf or not self.cookies:
            raise RuntimeError("airOS login did not establish a session")

    def request(self, method, path, body=None):
        headers = {"Accept": "application/json", "X-Requested-With": "XMLHttpRequest"}
        if self.cookies:
            headers["Cookie"] = "; ".join(f"{key}={cookie.coded_value}"
                                          for key, cookie in self.cookies.items())
        if self.csrf:
            headers["X-CSRF-ID"] = self.csrf
        if body is not None:
            headers["Content-Type"] = "application/x-www-form-urlencoded; charset=UTF-8"
            headers["Origin"] = f"https://{self.address}"
            headers["Referer"] = f"https://{self.address}/"
        with closing(http.client.HTTPSConnection(self.address, context=self.context, timeout=5,
                                                  source_address=self.source_address)) as conn:
            conn.connect()
            digest = sha256(conn.sock.getpeercert(binary_form=True)).hexdigest()
            if digest != self.fingerprint:
                raise RuntimeError("AP certificate does not match the pinned fingerprint")
            conn.request(method, path, body, headers)
            response = conn.getresponse()
            if response.status != 200:
                raise RuntimeError(f"airOS {path} returned HTTP {response.status}")
            for key, value in response.getheaders():
                if key.lower() == "set-cookie":
                    self.cookies.load(value)
            data = response.read(2_000_001)
            if len(data) > 2_000_000:
                raise RuntimeError("airOS response exceeds size limit")
            return (None if path == "/" else json.loads(data)), response.headers

    def status(self):
        return self.request("GET", "/status.cgi")[0]


def certificate_fingerprint(address, source=None):
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE
    source_address = (str(source), 0) if source else None
    with closing(http.client.HTTPSConnection(str(address), context=context, timeout=4,
                                              source_address=source_address)) as conn:
        conn.connect()
        return sha256(conn.sock.getpeercert(binary_form=True)).hexdigest()
