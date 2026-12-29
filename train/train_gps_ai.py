"""Trains the network in gps_ai.h: is the GPS being jammed or faked, and how large
is its error likely to be?

Every drive is simulated (test/gps_world.h): no real GPS data is used. The jammer,
blocked-sky and fake-signal effects are assumptions, see gps-neo6m.chip.c.
Three rounds: drives with the plain filter first, then drives with the network of
the round before in charge, because its decisions change what it sees next.

  pip install torch numpy
  python3 train/train_gps_ai.py 7000 15000      (drives a round, training steps)

Writes gps_ai.h from train/gps_ai.h.in. About 5 minutes on 2 CPU cores.
"""
import subprocess, sys, time, numpy as np, torch
torch.manual_seed(1); torch.set_num_threads(2)
DRIVES, STEPS = int(sys.argv[1]), int(sys.argv[2])
C, S = 18, 8
ROW = C + 9
num = lambda v: ('%.5g' % v if any(c in '%.5g' % v for c in '.e') else '%.5g.0' % v) + 'f'

def write(net):
    out, count = [], 0
    for i, k in enumerate((0, 2, 4), 1):
        for n, p in (('w%d' % i, net[k].weight), ('b%d' % i, net[k].bias)):
            a = p.detach().flatten().tolist(); count += len(a)
            rows = [','.join(map(num, a[j:j + 12])) for j in range(0, len(a), 12)]
            out.append('static const float %s[%d] = {\n  %s};' % (n, len(a), ',\n  '.join(rows)))
    text = open('train/gps_ai.h.in').read().replace('@WEIGHTS@', '\n'.join(out)).replace('@COUNT@', str(count))
    open('gps_ai.h', 'w').write(text)

def drives(first, guard):
    subprocess.run('g++ -O3 -march=native -w -Itest/mock train/make_drives.cpp -o /tmp/make_drives', shell=True, check=True)
    half = DRIVES // 2
    jobs = [subprocess.Popen(['/tmp/make_drives', str(first + k * half), str(half), str(guard), '/tmp/drives%d.bin' % k]) for k in (0, 1)]
    X, Y = [], []
    for k, j in enumerate(jobs):
        assert j.wait() == 0
        d = np.fromfile('/tmp/drives%d.bin' % k, 'f4').reshape(-1, ROW)
        clue = np.zeros((len(d), S, C), 'f4')
        for s in range(S):                                  # the last 8 seconds, zeros before the start
            back = S - 1 - s
            same = np.arange(len(d)) >= back
            same[back:] &= d[back:, 0] == d[:len(d) - back, 0]
            idx = np.arange(len(d)) - back
            clue[same, s] = d[idx[same], 1:C + 1]
        was = np.r_[-1, d[:-1, C + 3]]                          # the second in which a fake ends is unclear
        clear = ~((was > 0) & (d[:, C + 3] <= 0))
        X.append(clue.reshape(len(d), -1)); Y.append(np.c_[d[:, C + 1:], clear])
    return torch.from_numpy(np.concatenate(X)), torch.from_numpy(np.concatenate(Y).astype('f4'))

def losses(o, y):
    jam, fake, fix, clear = y[:, 0] > 0, y[:, 2] > 10, y[:, 3] > 0, y[:, 8] > 0
    bce = torch.nn.functional.binary_cross_entropy_with_logits
    a = bce(o[:, 0], jam.float())
    m = clear & ((y[:, 2] < 0) | fake)                       # a fake of under 10 m cannot be told apart
    b = bce(o[m, 1], fake[m].float())
    m = clear & fix & (y[:, 2] < 0)
    p, v = o[m, 2].clamp(-2, 6), o[m, 3].clamp(-5, 3)
    c = (p + (y[m, 4:6].clamp(-300, 300) ** 2).mean(1) / 2 * torch.exp(-2 * p)).mean()
    d = (v + (y[m, 6:8].clamp(-20, 20) ** 2).mean(1) / 2 * torch.exp(-2 * v)).mean()
    return a, b, c, d

L = torch.nn.Linear
net = torch.nn.Sequential(L(C * S, 24), torch.nn.ReLU(), L(24, 16), torch.nn.ReLU(), L(16, 4))
write(net); T = time.time(); data = []
for r in range(3):
    data.append(drives(1000000 * (r + 1), r > 0))
    X, Y = torch.cat([d[0] for d in data]), torch.cat([d[1] for d in data])
    opt = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-3)
    sch = torch.optim.lr_scheduler.OneCycleLR(opt, 4e-3, total_steps=STEPS)
    for i in range(STEPS):
        k = torch.randint(0, len(X), (2048,))
        a, b, c, d = losses(net(X[k]), Y[k])
        opt.zero_grad(); (a + 2 * b + 0.2 * c + 0.2 * d).backward()
        torch.nn.utils.clip_grad_norm_(net.parameters(), 1); opt.step(); sch.step()
        if i % 3000 == 0 or i == STEPS - 1:
            print('round', r + 1, i, *('%.4f' % z.item() for z in (a, b, c, d)), int(time.time() - T), 's', flush=True)
    write(net)
