"""Pseudo-terminal endpoint that stands in for the ESP32's UART0 (CONTRACT 3).

The emulator side owns the pty master; the slave is symlinked to e.g. /tmp/autocart_esp32_sim and opened by the
bridge exactly like /dev/autocart_esp32. The slave is put in raw mode and kept open here so that writes made while
no bridge is attached are neither echoed back nor fail with EIO.
"""
import errno
import os
import tty


class PtyLink:
    def __init__(self, link_path):
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        tty.setraw(self.master)
        os.set_blocking(self.master, False)
        self.slave_name = os.ttyname(self.slave)
        self.link_path = link_path
        try:
            if os.path.islink(link_path) or os.path.exists(link_path):
                os.unlink(link_path)
        except OSError:
            pass
        os.symlink(self.slave_name, link_path)
        self.dropped = 0

    def read(self, n=4096):
        try:
            return os.read(self.master, n)
        except BlockingIOError:
            return b''
        except OSError as e:
            if e.errno in (errno.EIO, errno.EAGAIN):
                return b''
            raise

    def write(self, data):
        try:
            k = os.write(self.master, data)
            if k < len(data):
                self.dropped += 1
        except BlockingIOError:
            self.dropped += 1          # buffer full (no reader): drop, never block (firmware rule 1.1)
        except OSError as e:
            if e.errno not in (errno.EIO, errno.EAGAIN):
                raise
            self.dropped += 1

    def drain_unread(self):
        """Discard bytes waiting in the slave input queue (nobody attached)."""
        os.set_blocking(self.slave, False)
        try:
            while os.read(self.slave, 65536):
                pass
        except (BlockingIOError, OSError):
            pass

    def close(self):
        try:
            if os.path.islink(self.link_path) and os.readlink(self.link_path) == self.slave_name:
                os.unlink(self.link_path)
        except OSError:
            pass
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass
