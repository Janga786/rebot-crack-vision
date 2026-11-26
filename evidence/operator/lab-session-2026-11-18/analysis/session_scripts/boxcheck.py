import csv, sys, numpy as np
for name in sys.argv[1:]:
    rows=list(csv.DictReader(open(name)))
    modes=[r["mode"] for r in rows]
    segs=[]; s=0
    for i in range(1,len(rows)+1):
        if i==len(rows) or modes[i]!=modes[s]:
            segs.append((modes[s],s,i)); s=i
    print("==",name.split("/")[-1])
    for m,a,b in segs:
        e=np.array([[float(r[f"j{j}_ref"])-float(r[f"j{j}_pos"]) for j in range(1,7)] for r in rows[a:b]])*1e3
        mx=np.abs(e).max(0)
        pos=np.array([[float(r[f"j{j}_pos"]) for j in range(1,7)] for r in rows[a:b]])*1e3
        drift=(pos[-1]-pos[min(len(pos)-1,200)]) if "hold" in m or m=="wait_go" else None
        print(f"  {m:11s} n={b-a:5d}  max|err| mrad " + " ".join(f"j{j+1} {mx[j]:5.1f}" for j in range(6)) + ("" if drift is None else "   drift after 1 s: "+" ".join(f"{d:+.1f}" for d in drift[:4])))
    p=[i for i,m in enumerate(modes) if m=="path"]
    e=np.array([[float(rows[i][f"j{j}_ref"])-float(rows[i][f"j{j}_pos"]) for j in (1,2,3,4)] for i in p])*1e3
    for c,j in enumerate((1,2,3,4)):
        x=e[:,c]-np.convolve(e[:,c],np.ones(200)/200,mode="same")
        F=np.abs(np.fft.rfft(x*np.hanning(len(x))))**2; f=np.fft.rfftfreq(len(x),0.005)
        band=F[(f>1.5)&(f<3.0)].sum(); tot=F[(f>0.5)&(f<20)].sum()
        print(f"  path j{j}: fast error (1 s detrended) rms {x.std():.2f} mrad, 1.5-3 Hz share {band/tot:.2f}")
