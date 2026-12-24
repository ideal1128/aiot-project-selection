# cnn_check.py -- read CNN core version/status and set Q_SHIFT values.
import mmap, os, struct

CORE = 0x40000000
fd = os.open('/dev/mem', os.O_RDWR | os.O_SYNC)
regs = mmap.mmap(fd, 0x1000, mmap.MAP_SHARED,
                 mmap.PROT_READ | mmap.PROT_WRITE, offset=CORE)

def rd(off):
    return struct.unpack('<I', regs[off:off + 4])[0]

def wr(off, val):
    regs[off:off + 4] = struct.pack('<I', val)

print('VERSION = 0x%08x' % rd(0x3c))
print('STATUS  = 0x%08x' % rd(0x04))
before = [rd(0x08 + 4 * i) for i in range(5)]
print('SHIFT_BEFORE =', before)
for i, s in enumerate((9, 9, 7, 7, 8)):
    wr(0x08 + 4 * i, s)
after = [rd(0x08 + 4 * i) for i in range(5)]
print('SHIFT_AFTER  =', after)
