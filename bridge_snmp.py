"""Read a paired airMAX link using SNMP v2c GET/GETNEXT over UDP."""

import secrets
import socket


AIRMAX = (1, 3, 6, 1, 4, 1, 41112, 1, 4)
WLAN = AIRMAX + (5, 1)
STATIONS = AIRMAX + (7, 1)
AP_MAC = bytes.fromhex("58 D6 1F E4 73 3C")


def tlv(tag, data):
    size = len(data)
    length = bytes([size]) if size < 128 else bytes([0x82]) + size.to_bytes(2, "big")
    return bytes([tag]) + length + data


def parts(data):
    position = 0
    while position < len(data):
        if position + 2 > len(data):
            raise ValueError("Truncated SNMP header")
        tag, size = data[position:position + 2]
        position += 2
        if size >= 128:
            width = size - 128
            if not 1 <= width <= 2 or position + width > len(data):
                raise ValueError("Invalid SNMP length")
            size = int.from_bytes(data[position:position + width], "big")
            position += width
        if position + size > len(data):
            raise ValueError("Truncated SNMP value")
        yield tag, data[position:position + size]
        position += size


def encode_oid(oid):
    encoded = bytearray()
    for value in (oid[0] * 40 + oid[1], *oid[2:]):
        octets = [value & 127]
        while value >= 128:
            value >>= 7
            octets.append(128 | (value & 127))
        encoded.extend(reversed(octets))
    return tlv(6, encoded)


def decode_oid(raw):
    values = []
    value = 0
    for octet in raw:
        value = (value << 7) | (octet & 127)
        if octet < 128:
            values.append(value)
            value = 0
    if not values or raw[-1] >= 128:
        raise ValueError("Malformed SNMP OID")
    first = min(values[0] // 40, 2)
    return (first, values[0] - first * 40, *values[1:])


def query(host, community, oids, next_oid=False):
    request = secrets.randbelow(2**30)
    version = (2, b"\x01")
    access = (4, community)
    request_id = (2, request.to_bytes(4, "big"))
    zero = (2, b"\x00")
    binds = tlv(0x30, b"".join(tlv(0x30, encode_oid(oid) + tlv(5, b"")) for oid in oids))
    pdu = tlv(0xa1 if next_oid else 0xa0, tlv(*request_id) + tlv(*zero) + tlv(*zero) + binds)
    wire = tlv(0x30, tlv(*version) + tlv(*access) + pdu)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(1.5)
        sock.connect((str(host), 161))
        sock.send(wire)
        try:
            data = sock.recv(8192)
        except OSError as error:
            raise RuntimeError(f"{host}: no SNMP v2c response on UDP 161") from error
    [(kind, body)] = parts(data)
    actual_version, actual_access, (response, body) = parts(body)
    (id_tag, identity), (stat_tag, status), (_, _), (list_tag, data) = parts(body)
    if (kind, response, id_tag, stat_tag, list_tag) != (0x30, 0xa2, 2, 2, 0x30):
        raise ValueError("Unexpected SNMP response")
    if actual_version != version or actual_access != access or int.from_bytes(identity, "big") != request:
        raise ValueError("SNMP response identity mismatch")
    if int.from_bytes(status, "big"):
        raise RuntimeError(f"{host}: SNMP agent returned error {int.from_bytes(status, 'big')}")
    output = {}
    for tag, row in parts(data):
        (oid_tag, oid), (value_tag, raw) = parts(row)
        if tag != 0x30 or oid_tag != 6:
            raise ValueError("Invalid SNMP variable binding")
        output[decode_oid(oid)] = int.from_bytes(raw, "big", signed=True) if value_tag == 2 else (
            raw if value_tag == 4 else None
        )
    return output


class AirOSSNMP:
    def __init__(self, ap, station, community, station_mac, ap_mac=AP_MAC):
        self.ap, self.station, self.community = ap, station, community
        self.station_mac = bytes.fromhex(station_mac.replace(":", ""))
        self.ap_mac = ap_mac
        self.ap_index = self.find_index(ap, STATIONS + (1,), self.station_mac)
        self.station_index = self.find_index(station, WLAN + (4,), ap_mac)

    def find_index(self, host, column, mac):
        cursor = column
        for _ in range(16):
            [(oid, value)] = query(host, self.community, [cursor], next_oid=True).items()
            if oid[:len(column)] != column or oid <= cursor:
                break
            if value == mac:
                return oid[len(column):]
            cursor = oid
        raise RuntimeError(f"{host}: paired MAC {mac.hex(':')} is absent in the airMAX MIB")

    def sample(self):
        a = [STATIONS + (column,) + self.ap_index for column in (1, 3, 4)]
        b = [WLAN + (column,) + self.station_index for column in (4, 5, 8)]
        ap = query(self.ap, self.community, a)
        sta = query(self.station, self.community, b)
        if ap.get(a[0]) != self.station_mac or sta.get(b[0]) != self.ap_mac:
            raise RuntimeError("SNMP peer identity changed or the link disconnected")
        left, right = ap.get(a[1]), sta.get(b[1])
        if any(type(n) is not int or not -130 <= n < 0 for n in (left, right)):
            raise RuntimeError("SNMP did not return valid paired RSSI readings")
        return dict(station_mac=self.station_mac.hex(":"), ap_rx_dbm=left, station_rx_dbm=right,
                    ap_noise_dbm=ap.get(a[2]), station_noise_dbm=sta.get(b[2]),
                    ap_chainrssi_raw=None, station_chainrssi_raw=None)
