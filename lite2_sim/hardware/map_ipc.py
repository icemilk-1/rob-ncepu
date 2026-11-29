"""One bounded shared grid buffer per local ingress connection (Python 2/3)."""
import errno
import mmap
import os
import re
import stat
import struct
import tempfile


CAPABILITY = 'map_mmap_v1'
DIRECTORY = '/dev/shm'
PREFIX = 'airace-grid-'
CAPACITY = 16 * 1024 * 1024
HEADER = struct.Struct('<QQ')  # wire sequence, byte count
BUFFER_SIZE = HEADER.size + CAPACITY


class GridBuffer(object):
    def __init__(self, fd, path=None):
        self.fd = fd
        self.path = path
        self.mapping = mmap.mmap(fd, BUFFER_SIZE)

    @classmethod
    def create(cls):
        fd, path = tempfile.mkstemp(prefix=PREFIX, dir=DIRECTORY)
        try:
            # Reserve tmpfs pages up front so a full mount falls back safely.
            os.posix_fallocate(fd, 0, BUFFER_SIZE)
            return cls(fd, path)
        except BaseException:
            os.close(fd)
            os.unlink(path)
            raise

    @classmethod
    def open_writer(cls, token):
        if not re.match(r'\Aairace-grid-[a-z0-9_]{8}\Z', token):
            raise ValueError('invalid_map_buffer_token')
        path = os.path.join(DIRECTORY, token)
        fd = os.open(path, os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK)
        try:
            info = os.fstat(fd)
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                    or stat.S_IMODE(info.st_mode) != 0o600 or info.st_size != BUFFER_SIZE):
                raise ValueError('invalid_map_buffer_file')
            return cls(fd)
        except BaseException:
            os.close(fd)
            raise

    @property
    def token(self):
        return os.path.basename(self.path)

    def unlink(self):
        if self.path is not None:
            try:
                os.unlink(self.path)
            except OSError as error:
                if error.errno != errno.ENOENT:
                    raise
            self.path = None

    def close(self):
        try:
            self.mapping.close()
        finally:
            os.close(self.fd)
            self.unlink()

    def write(self, sequence, raw):
        import fcntl

        fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            self.mapping[HEADER.size:HEADER.size + len(raw)] = raw
            self.mapping[:HEADER.size] = HEADER.pack(sequence, len(raw))
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)

    def read_latest(self, sequence, size):
        import fcntl

        if not 0 < size <= CAPACITY:
            raise ValueError('invalid_shared_map_size')
        try:
            fcntl.flock(self.fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except IOError as error:
            if error.errno in (errno.EAGAIN, errno.EACCES):
                return None  # a newer snapshot is being written
            raise
        try:
            actual, stored_size = HEADER.unpack(self.mapping[:HEADER.size])
            if actual > sequence:
                return None
            if actual != sequence or stored_size != size:
                raise ValueError('shared_map_header_mismatch')
            return self.mapping[HEADER.size:HEADER.size + size]
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)
