import sys, os, json, numpy as np
from crackvision import gravity_model as gm
R=os.path.expanduser('~/rebot_setup/runs/')
for n in sys.argv[1:]:
    run=gm.load_run(R+n+'.csv'); t=run['t']; mode=run['mode']
    dt=np.r_[np.nan,np.diff(t)*1e3]
    ch=mode=='chain_hold'
    idx=np.flatnonzero(np.diff(np.r_[0,ch.astype(int),0]))
    print('=====',n)
    for a,b in zip(idx[::2],idx[1::2]):
        d=dt[a:b]; g=np.flatnonzero(d>10)
        print('  chain_hold %.2f..%.2f (%.2f s): >10ms %d (%.1f%%), >20ms %d, max %.1f; gaps>10ms span %s s after start; 1s-binned counts %s'%(t[a],t[b-1],t[b-1]-t[a],len(g),100*len(g)/max(1,b-a),(d>20).sum(),np.nanmax(d),
              (round(t[a+g[0]]-t[a],2),round(t[a+g[-1]]-t[a],2)) if len(g) else None, np.histogram(t[a+g]-t[a],bins=np.arange(0,t[b-1]-t[a]+1,1))[0].tolist() if len(g) else []))
    # periodicity of >10ms gaps outside chain_hold
    g=np.flatnonzero((dt>10)&~ch)
    if len(g)>3:
        iv=np.diff(t[g]); print('  non-hold >10ms gaps: n=%d, interval median %.2f s, min %.2f'%(len(g),np.median(iv),iv.min()))
    # what else: mean dt in chain_hold vs path
    print('  mean dt: chain_hold %.2f path %.2f'%(np.nanmean(dt[ch]) if ch.any() else np.nan, np.nanmean(dt[mode=='path'])))
