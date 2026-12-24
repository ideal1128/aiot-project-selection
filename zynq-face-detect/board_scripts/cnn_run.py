# cnn_run.py -- run the CNN core once over AXI DMA on the board.
import mmap, os, struct, sys, time
sys.path.insert(0, '/tmp')
from pl_dma_test import Dma, Arena, PhysBuf

CORE = 0x40000000
fd = os.open('/dev/mem', os.O_RDWR | os.O_SYNC)
regs = mmap.mmap(fd, 0x1000, mmap.MAP_SHARED,
                 mmap.PROT_READ | mmap.PROT_WRITE, offset=CORE)

def rd(off):
    return struct.unpack('<I', regs[off:off + 4])[0]

def wr(off, val):
    regs[off:off + 4] = struct.pack('<I', val)

img = [int(x.strip(), 16) for x in open('/tmp/img.hex') if x.strip()]
assert len(img) == 9216, len(img)

arena = Arena(32)
base = arena.find_run(4)
if base is None:
    print('NO_RUN')
    sys.exit(2)
print('arena_base=%d phys=0x%08x' % (base, arena.phys_at(base)))

p = PhysBuf(arena.phys_at(base), 16384)
p.write(0, bytes(img))

print('VERSION=0x%08x STATUS=0x%08x' % (rd(0x3c), rd(0x04)))
for i, s in enumerate((9, 9, 7, 7, 8)):
    wr(0x08 + 4 * i, s)
wr(0x00, 0)
wr(0x00, 1)          # start_pulse -> S_LOAD

dma = Dma()
dma.reset()
dma.s2mm_start(p.phys_at(9216), 288)
t0 = time.time()
dma.mm2s(p.phys_at(0), 9216)
dma.s2mm_wait()
t1 = time.time()
print('DMA_MS=%.3f' % ((t1 - t0) * 1000.0))

out = p.read(9216, 288)
words = list(struct.unpack('<72I', out))
gold = [int(x.strip(), 16) for x in open('/tmp/golden.hex') if x.strip()]
bad = 0
for i, g in enumerate(gold):
    packed = words[2 * i] | ((words[2 * i + 1] & 0xff) << 32)
    if packed != (g & 0xffffffffff):
        bad += 1
        if bad <= 6:
            print('MISMATCH %d got=%010x ref=%010x' % (i, packed, g & 0xffffffffff))
print('MATCH %d/36 bad=%d' % (len(gold) - bad, bad))
for i, w in enumerate(words):
    print('%02d %08x' % (i, w))
print('STATUS_AFTER=0x%08x' % rd(0x04))
