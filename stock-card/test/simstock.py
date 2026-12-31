#!/usr/bin/env python3
"""Simulated STOCK card (RNR ECO MOTION 2.0), made from the published protocol descriptions.
simstock.py SOCKET LOG [slice_us=5020] [drop=N] [estop=SECONDS] [mute=SECONDS]
drop: lose the Nth moving slice. estop: press e-stop so long after the first slice. mute: stop reporting."""
import json, os, select, socket, struct, sys, time
path, log = sys.argv[1:3]
opt = dict(a.split('=') for a in sys.argv[3:])
SL = int(opt.get('slice_us', 5020)) / 1e6
drop, estop, mute = int(opt.get('drop', 0)), float(opt.get('estop', 0)), float(opt.get('mute', 0))
if os.path.exists(path): os.unlink(path)
srv = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET); srv.bind(path); srv.listen(1)
c, _ = srv.accept()
pos = [0] * 4; frm = [0] * 4; q = []; cur = None; t_cur = 0.0; state = 0; pre = False; ack = 0; outs = 0; pwm = 0; cfg = None
first = None; moving_n = 0; last = [0] * 4; estop_on = False; muted = False
R = dict(slices=0, gaps_moving=0, max_change=0, max_queue=0, rejected=0, unknown=0, seq_errors=0, runs=0, cancels=0, dropped=0, out_log=[], trace=[])
want = None; t_rep = time.monotonic(); dry = False
def finish(now):
    """run everything that's due"""
    global cur, t_cur, pos, frm, state, last, dry, outs
    while True:
        if cur is None:
            if not q:
                if state == 7: state = 1
                return
            cur = q.pop(0); frm = list(pos)
            if dry or R['slices'] == 0 or t_cur < now - SL: t_cur = now
            dry = False
            o = cur[4]
            if o != outs: outs = o; R['out_log'].append([round(now, 3), outs, pwm])
            R['max_change'] = max([R['max_change']] + [abs(cur[i] - last[i]) for i in range(4)]); last = list(cur[:4])
        if now < t_cur + SL:
            f = max(0, (now - t_cur) / SL); pos = [frm[i] + int(cur[i] * f) for i in range(4)]; return
        pos = [frm[i] + cur[i] for i in range(4)]; R['slices'] += 1
        if any(cur[:4]): R['trace'].append(list(pos))
        cur = None; t_cur += SL
        if not q and state == 6:
            dry = True
            if any(last): R['gaps_moving'] += 1
def halt(to):
    global q, cur, state, last
    q = []; cur = None; state = to; last = [0] * 4; R['cancels'] += 1
try:
    while True:
        r, _, _ = select.select([c], [], [], 0.002)
        now = time.monotonic(); finish(now)
        if first and estop and now - first > estop and not estop_on: estop_on = True; halt(0)
        if first and mute and now - first > mute: muted = True
        for _ in range(8 if r else 0):
            try: b = c.recv(64, socket.MSG_DONTWAIT)
            except BlockingIOError: break
            if not b: raise ConnectionError
            if len(b) != {2: 9, 3: 27}.get(b[0]): R['unknown'] += 1; continue
            op, seq = b[1], b[3] | b[4] << 8
            if want is not None and seq != want and op != 7: R['seq_errors'] += 1
            want = (seq + 1) & 0xffff; ack = seq
            if op == 7: pre = True
            elif op == 2: state = 1 if pre and not estop_on and state == 0 else state; pre = False
            elif op == 9:
                v = struct.unpack('<4i', b[5:21]); pos = [v[i] if b[21] >> i & 1 else pos[i] for i in range(4)]
            elif op == 15: cfg = list(b[5:18])
            elif op == 4:
                if state not in (1, 6): R['rejected'] += 1; continue
                if state == 1: state = 6; R['runs'] += 1; first = first or now
                s = struct.unpack('<4i', b[9:25])
                if any(s):
                    moving_n += 1
                    if moving_n == drop: R['dropped'] += 1; continue
                if any(abs(v) > 500 for v in s): R['rejected'] += 1
                q.append(s + (b[25],)); R['max_queue'] = max(R['max_queue'], len(q))
            elif op == 6: state = 7 if state == 6 else state
            elif op == 8: halt(1 if state else 0)
            elif op == 1: halt(0)
            elif op == 3: outs = b[5]; R['out_log'].append([round(now, 3), outs, pwm])
            elif op == 14: pwm = b[5] | b[6] << 8; R['out_log'].append([round(now, 3), outs, pwm])
            else: R['unknown'] += 1
        finish(now)
        if now >= t_rep and not muted:
            t_rep = max(t_rep + 0.05, now)
            rep = bytearray(49); rep[0] = 1; rep[1] = state; rep[2] = 0x20 if estop_on else 0; rep[3:5] = struct.pack('<H', ack)
            for i in range(4): rep[9 + 8 * i:13 + 8 * i] = struct.pack('<i', pos[i])
            rep[41] = outs; rep[42] = 0x0c; c.send(bytes(rep))
except (ConnectionError, BrokenPipeError): pass
R.update(final=pos, outputs=outs, pwm=pwm, state=state, config=cfg)
json.dump(R, open(log, 'w'))
