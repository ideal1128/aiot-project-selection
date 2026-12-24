# serial_server.py -- UART protocol server for the CNN accelerator (board side).
# Run with: stty raw -echo; exec python3 -u serial_server.py 2>/tmp/serial.log
import mmap, os, select, struct, sys, termios, time
sys.path.insert(0, '/tmp')
from pl_dma_test import Dma, Arena, PhysBuf

CORE = 0x40000000
MAGIC = 0x46414345
IN_BYTES = 9216
OUT_BYTES = 288

fd = os.open('/dev/mem', os.O_RDWR | os.O_SYNC)
regs = mmap.mmap(fd, 0x1000, mmap.MAP_SHARED,
                 mmap.PROT_READ | mmap.PROT_WRITE, offset=CORE)

def rd(off):
    return struct.unpack('<I', regs[off:off + 4])[0]

def wr(off, val):
    regs[off:off + 4] = struct.pack('<I', val)

for i, s in enumerate((9, 9, 7, 7, 8)):
    wr(0x08 + 4 * i, s)

arena = Arena(32)
base = arena.find_run(4)
if base is None:
    print('NO_RUN', file=sys.stderr)
    sys.exit(2)
p = PhysBuf(arena.phys_at(base), 16384)
dma = Dma()
dma.reset()
print('server ready version=0x%08x base=0x%08x' %
      (rd(0x3c), arena.phys_at(base)), file=sys.stderr)

termios.tcflush(0, termios.TCIFLUSH)   # drop the launch command's trailing CRLF
inp = sys.stdin.buffer
outp = sys.stdout.buffer

def read_exact(n):
    buf = b''
    while len(buf) < n:
        b = inp.read(n - len(buf))
        if not b:
            return None
        buf += b
    return buf

def run_one(img):
    p.write(0, img)
    wr(0x00, 0)
    wr(0x00, 1)
    dma.s2mm_start(p.phys_at(IN_BYTES), OUT_BYTES)
    t0 = time.time()
    dma.mm2s(p.phys_at(0), IN_BYTES)
    dma.s2mm_wait()
    return p.read(IN_BYTES, OUT_BYTES), int((time.time() - t0) * 1e6)

while True:
    r, _, _ = select.select([0], [], [], 600.0)
    if not r:
        print('idle timeout', file=sys.stderr)
        break
    hdr = read_exact(12)
    if hdr is None:
        break
    magic, seq, n, flags = struct.unpack('<IIHH', hdr)
    if magic != MAGIC or n == 0 or n > 4:
        print('bad header magic=%x n=%d' % (magic, n), file=sys.stderr)
        break
    tiles = []
    for _ in range(n):
        t = read_exact(IN_BYTES)
        if t is None:
            break
        tiles.append(t)
    if len(tiles) != n:
        break
    t_all0 = time.time()
    preds = []
    for t in tiles:
        o, t_us = run_one(t)
        preds.append(o)
    total_us = int((time.time() - t_all0) * 1e6)
    outp.write(struct.pack('<IIHHI', MAGIC, seq, n, 0, total_us))
    for o in preds:
        outp.write(o)
    outp.flush()
    print('req seq=%d n=%d total_us=%d' % (seq, n, total_us), file=sys.stderr)
