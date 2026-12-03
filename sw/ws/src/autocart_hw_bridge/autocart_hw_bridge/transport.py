"""Serial transport for the bridge (CONTRACT 1.1, 1.7). Works on the real ESP32 port and on the sim pty.

- Port open without auto-reset: Serial() built unopened, rts=False first, then dtr=False, then open().
- A dedicated reader thread decodes frames and calls on_frame(type, seq, msg) / on_raw_text(str).
- Writes are serialized by a lock; the per-direction seq counter lives here.
- If the port disappears (USB unplug, sim restart) the reader closes it and reopens every `reopen_s`; on_open() is
  called after every successful open (the bridge sends HELLO_REQ there).
"""
import os
import threading
import time

import serial

from . import protocol as P


class SerialTransport:
    def __init__(self, port, baud, on_frame, on_raw_text=None, on_open=None, on_close=None, log=None,
                 reopen_s=1.0):
        self.port, self.baud = port, baud
        self.on_frame, self.on_open, self.on_close = on_frame, on_open, on_close
        self.log = log or (lambda lvl, msg: None)
        self.reopen_s = reopen_s
        # THERMAL 0x04 is reserved (AMG8833 removed): not accepted, counted as an unknown type by the decoder
        self.decoder = P.FrameDecoder(accept={P.STATE, P.TOF, P.ACK, P.HELLO, P.LOG, P.FAULT},
                                      on_raw_text=on_raw_text)
        self.ser = None
        self.tx_seq = 0
        self.tx_lock = threading.RLock()   # re-entrant: send_reliable reserves the seq around send()
        self.tx_frames = 0
        self.tx_errors = 0
        self.opens = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='serial_reader', daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        self._close()

    @property
    def is_open(self):
        return self.ser is not None

    def _open(self):
        if not os.path.exists(self.port):
            return False
        s = serial.Serial()
        s.port = self.port
        s.baudrate = self.baud
        s.timeout = 0.02
        s.write_timeout = 0.05
        s.rts = False          # RTS before DTR: neither edge may pulse EN (1.7)
        s.dtr = False
        try:
            s.open()
        except (serial.SerialException, OSError) as e:
            self.log('warn', 'cannot open %s: %s' % (self.port, e))
            return False
        try:
            s.reset_input_buffer()
        except (serial.SerialException, OSError):
            pass
        self.ser = s
        self.decoder.buf.clear()
        self.decoder.reset_seq()
        self.opens += 1
        self.log('info', 'opened %s at %d baud' % (self.port, self.baud))
        if self.on_open:
            self.on_open()
        return True

    def _close(self):
        s, self.ser = self.ser, None
        if s is not None:
            try:
                s.close()
            except Exception:  # noqa: BLE001
                pass
            if self.on_close:
                self.on_close()

    def send(self, msg_type, payload):
        """Encode and write one frame. Returns the seq used, or None if the port is closed / the write failed."""
        with self.tx_lock:
            s = self.ser
            if s is None:
                return None
            seq = self.tx_seq
            frame = P.encode_frame(msg_type, seq, payload)
            try:
                s.write(frame)
            except (serial.SerialException, OSError) as e:
                self.tx_errors += 1
                self.log('warn', 'write failed: %s' % e)
                return None
            self.tx_seq = (self.tx_seq + 1) & 0xFF
            self.tx_frames += 1
            return seq

    def _run(self):
        last_try = 0.0
        while not self._stop.is_set():
            if self.ser is None:
                now = time.monotonic()
                if now - last_try < self.reopen_s:
                    time.sleep(0.05)
                    continue
                last_try = now
                if not self._open():
                    continue
            try:
                data = self.ser.read(max(1, self.ser.in_waiting or 1))
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                if self._stop.is_set():
                    break
                self.log('error', 'serial read failed (%s); reopening' % e)
                self._close()
                continue
            if not data:
                continue
            for t, seq, msg in self.decoder.feed(data):
                try:
                    self.on_frame(t, seq, msg)
                except Exception as e:  # noqa: BLE001  a bad callback must not kill the reader
                    self.log('error', 'frame handler raised: %r' % e)
