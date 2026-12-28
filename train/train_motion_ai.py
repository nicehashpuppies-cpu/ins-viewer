"""Trains the network in motion_ai.h: is the sensor really accelerating or turning,
or is it only being shaken?

Input: the last 128 samples (1.28 s) of the 6 readings minus what the filter expects.
Output: the chance that there is no real motion right now.
All motion is made up on the fly: shaking at 6-45 Hz, rocking at 1.5-6 Hz, pushes,
drives, turns, sensor noise and small offsets. No real sensor data is used. Shaking
near 17 and 31 Hz, the sketch's own "vib" command, is left out of the training.

  pip install torch numpy
  python3 train/train_motion_ai.py 26000      (about 10 minutes on 2 CPU cores)
"""
import torch, math, time, sys
torch.manual_seed(1); torch.set_num_threads(2)
L=128; DT=.01; SA=1/1.5; SW=1/.05
t=torch.arange(L)*DT
def batch(B, held=False):
    r=lambda *s: torch.rand(*s)
    x=torch.zeros(B,6,L)
    # shaking: fast (6-45 Hz) and/or slow rocking (1.5-6 Hz), 1-3 tones, changing strength
    fast=(r(B)<.6).float(); slow=(r(B)<.5).float()
    for lo,hi,on,mx in ((6,45,fast,2.2),(1.5,6,slow,1.4)):
        n=torch.randint(1,4,(B,))
        amp=mx*r(B)**1.3
        for i in range(3):
            f=lo+(hi-lo)*r(B)
            if not held:                       # frequencies kept back for testing
                bad=((f>15)&(f<19))|((f>29)&(f<33)); f=torch.where(bad,f+4.5,f)
            use=(i<n).float()*on
            m=1-.6*r(B)[:,None]*(.5+.5*torch.sin(2*math.pi*((.1+.8*r(B))[:,None]*t+r(B)[:,None])))
            ph=2*math.pi*(f[:,None,None]*t+r(B,6)[:,:,None])
            g=torch.cat([(2*r(B,3)-1)*(amp/n)[:,None], (.02*r(B,3))/n[:,None]],1)
            x+=torch.sin(ph)*(g*use[:,None])[:,:,None]*m[:,None]
    # real motion: up to 2 pieces of acceleration, some turning
    acc=torch.zeros(B,3,L); w=torch.zeros(B,3,L)
    has=(r(B)<.65).float()
    for k in range(2):
        a0=-2.5+3.8*r(B); d=.4+3*r(B)**2; on=((t>=a0[:,None])&(t<(a0+d)[:,None])).float()
        ramp=(.02+.3*r(B)*(r(B)<.4)); on=on*((t-a0[:,None])/ramp[:,None]).clamp(0,1)
        size=.15*torch.exp(r(B)*math.log(4/.15)); th=2*math.pi*r(B)
        dr=torch.stack([torch.cos(th),torch.sin(th),.1*torch.randn(B)],1)
        keep=has*(1. if k==0 else (r(B)<.3).float())
        acc+=dr[:,:,None]*(size*keep)[:,None,None]*on[:,None]
    turn=(r(B)<.2).float(); a0=-2.5+3.8*r(B); d=.4+3*r(B); on=((t>=a0[:,None])&(t<(a0+d)[:,None])).float()
    ax=torch.randn(B,3)*torch.tensor([.3,.3,1.]); ax/=ax.norm(dim=1,keepdim=True)
    w+=ax[:,:,None]*(turn*(.035*torch.exp(r(B)*math.log(1.5/.035))))[:,None,None]*on[:,None]
    x+=torch.cat([acc,w],1)
    x[:,:3]+=.05*torch.randn(B,3,1)+.033*torch.randn(B,3,L); x[:,3:]+=.0012*torch.randn(B,3,1)+.00142*torch.randn(B,3,L)
    now=(acc[:,:,-1].norm(dim=1)>.1)|(w[:,:,-1].norm(dim=1)>.02)
    x[:,:3]*=SA; x[:,3:]*=SW
    return x.clamp(-4,4), (~now).float()
net=torch.nn.Sequential(torch.nn.Conv1d(6,12,8,4),torch.nn.ReLU(),torch.nn.Conv1d(12,16,5,2),torch.nn.ReLU(),torch.nn.Flatten(),torch.nn.Linear(16*14,16),torch.nn.ReLU(),torch.nn.Linear(16,1))
print('numbers in the network:',sum(p.numel() for p in net.parameters()))
S=int(sys.argv[1]); opt=torch.optim.AdamW(net.parameters(),3e-3,weight_decay=1e-4); sch=torch.optim.lr_scheduler.OneCycleLR(opt,6e-3,total_steps=S)
T=time.time()
for i in range(S):
    x,y=batch(1024); o=net(x)[:,0]
    wt=torch.where(y>0,1.,2.)                 # calling real motion "still" is the worse mistake
    loss=(torch.nn.functional.binary_cross_entropy_with_logits(o,y,reduction='none')*wt).mean()
    opt.zero_grad(); loss.backward(); opt.step(); sch.step()
    if i%500==0 or i==S-1: print(i,round(loss.item(),4),int(time.time()-T),'s',flush=True)
with torch.no_grad():
    for h in (False,True):
        x,y=batch(100000,h); p=torch.sigmoid(net(x)[:,0])
        for q in (.5,.8,.9,.95): print('all frequencies' if h else 'trained frequencies',q,'still seen %.3f  motion called still %.4f'%((p[y>0]>q).float().mean(),(p[y==0]>q).float().mean()))
    # print the network as C++ arrays, ready to paste into motion_ai.h
    sd=net.state_dict()
    num=lambda v: ('%.5g'%v if '.' in '%.5g'%v or 'e' in '%.5g'%v else '%.5g.0'%v)+'f'
    with open('weights.inc','w') as out:
        for n,k in (('conv1','0.weight'),('conv1_bias','0.bias'),('conv2','2.weight'),('conv2_bias','2.bias'),
                    ('dense1','5.weight'),('dense1_bias','5.bias'),('dense2','7.weight'),('dense2_bias','7.bias')):
            a=sd[k].flatten().tolist(); out.write('static const float %s[%d] = {%s};\n'%(n,len(a),','.join(map(num,a))))
