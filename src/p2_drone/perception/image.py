"""RGB normalization and stream health; no ROS, OpenCV or flight dependencies."""
from dataclasses import dataclass, field
import math
from pathlib import Path
import struct
import zlib


def rgb_bytes(width, height, encoding, step, data):
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}
    if type(width) is not int or type(height) is not int or min(width, height) <= 0 or encoding not in channels:
        raise ValueError('invalid dimensions/encoding')
    n = channels[encoding]
    if type(step) is not int or step < width*n or len(data) != step*height:
        raise ValueError('invalid stride/payload length')
    raw = bytes(data)
    if step != width*n:
        raw = b''.join(raw[y*step:y*step+width*n] for y in range(height))
    if encoding == 'rgb8':
        return raw
    out = bytearray(width*height*3)
    red, blue = (2, 0) if encoding.startswith('bgr') else (0, 2)
    out[0::3], out[1::3], out[2::3] = raw[red::n], raw[1::n], raw[blue::n]
    return bytes(out)


def save_png(path, width, height, rgb):
    if len(rgb) != width*height*3:
        raise ValueError('invalid RGB payload')
    def chunk(kind, data):
        return struct.pack('!I', len(data))+kind+data+struct.pack('!I', zlib.crc32(kind+data)&0xffffffff)
    rows = b''.join(b'\0'+rgb[y*width*3:(y+1)*width*3] for y in range(height))
    payload = b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('!2I5B',width,height,8,2,0,0,0))+chunk(b'IDAT',zlib.compress(rows))+chunk(b'IEND',b'')
    with Path(path).open('xb') as stream:
        stream.write(payload)


@dataclass
class StreamHealth:
    timeout: float = 1.0
    received: list = field(default_factory=list)
    source: list = field(default_factory=list)
    rejected: int = 0
    interruptions: int = 0
    _missing: bool = False

    def accept(self, stamp, wall):
        if not math.isfinite(stamp) or not math.isfinite(wall) or (self.source and stamp <= self.source[-1]) or (self.received and wall < self.received[-1]):
            self.rejected += 1
            return False
        self.source.append(stamp)
        self.received.append(wall)
        self._missing = False
        return True

    def check(self, now, started):
        missing = now-(self.received[-1] if self.received else started) > self.timeout
        if missing and not self._missing:
            self.interruptions += 1
        self._missing = missing
        return missing

    def summary(self):
        def rate(values):
            return (len(values)-1)/(values[-1]-values[0]) if len(values)>1 and values[-1]>values[0] else None
        return dict(valid_frames=len(self.source), rejected_timestamps=self.rejected,
                    receive_hz_wall=rate(self.received), source_hz_simulation=rate(self.source),
                    span_wall_seconds=self.received[-1]-self.received[0] if self.received else 0,
                    span_simulation_seconds=self.source[-1]-self.source[0] if self.source else 0,
                    max_receive_gap_seconds=max((b-a for a,b in zip(self.received,self.received[1:])), default=None),
                    interruptions=self.interruptions, final_missing=self._missing)
