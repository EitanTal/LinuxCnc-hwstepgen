import os, select, struct, time
fd = os.open('/dev/hidraw0', os.O_RDONLY | os.O_NONBLOCK); b = b''
for _ in range(4):
    if select.select([fd], [], [], 0.5)[0]: b = os.read(fd, 64)
print('state', b[1], 'ack', b[3] | b[4] << 8, 'pos', struct.unpack('<8i', b[9:41])[::2], 'outputs', b[41])
