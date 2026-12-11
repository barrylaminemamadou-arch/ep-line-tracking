# -*- coding: utf-8 -*-
"""独立原生 H.264 解码进程；仅通过 stdin/stdout 的二进制帧协议通信。"""
import pickle
import struct
import sys

import libmedia_codec


_HEADER = struct.Struct("!I")
_MAX_MESSAGE = 64 * 1024 * 1024


def read_exact(size):
    data = bytearray()
    while len(data) < size:
        chunk = sys.stdin.buffer.read(size - len(data))
        if not chunk:
            return None
        data.extend(chunk)
    return bytes(data)


def send(message):
    payload = pickle.dumps(message, protocol=4)
    sys.stdout.buffer.write(_HEADER.pack(len(payload)))
    sys.stdout.buffer.write(payload)
    sys.stdout.buffer.flush()


def main():
    decoder = libmedia_codec.H264Decoder()
    while True:
        header = read_exact(_HEADER.size)
        if header is None:
            return 0
        size = _HEADER.unpack(header)[0]
        if not 0 < size <= _MAX_MESSAGE:
            raise ValueError("invalid H.264 request size: %d" % size)
        data = read_exact(size)
        if data is None:
            return 0
        try:
            decoded = decoder.decode(data)
            frames = [(bytes(frame), int(width), int(height), int(stride))
                      for frame, width, height, stride in decoded]
            send(("ok", frames))
        except Exception as exc:
            # Python 层异常可报告给父进程；原生崩溃由父进程的 EOF/超时兜底。
            send(("error", repr(exc)))
            decoder = libmedia_codec.H264Decoder()


if __name__ == "__main__":
    sys.exit(main())
