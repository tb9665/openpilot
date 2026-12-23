"""TEST ONLY. Builds PACMParkAssitCmd (0x337) frames the way the Volt's factory parking module does."""

PARK_ADDR = 0x337
PARK_BUS = 2
CAN_PER_DEG = 16
START_FRAMES = 6


def park_frame(angle_raw: int, counter: int, request: bool, start_marker: bool = False) -> bytes:
  assert -0x8000 <= angle_raw <= 0x7FFF and 0 <= counter <= 3
  angle = angle_raw & 0xFFFF
  req = 2 if request else 0
  checksum = -((req << 16) + angle + counter) & 0x3FFFF
  byte0 = ((3 - counter) << 4) | 0x8 | counter if start_marker else ((-counter & 0x3) << 4) | counter
  return bytes([byte0, req, angle >> 8, angle & 0xFF, (counter << 2) | (checksum >> 16), (checksum >> 8) & 0xFF, checksum & 0xFF])


def parse_park_frame(dat: bytes) -> tuple[int, int, bool, bool]:
  angle = (dat[2] << 8) | dat[3]
  return angle - 0x10000 if angle > 0x7FFF else angle, (dat[4] >> 2) & 0x3, dat[1] == 2, bool(dat[0] & 0x8)
