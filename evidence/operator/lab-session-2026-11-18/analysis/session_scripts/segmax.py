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
        t=np.array([float(r["t_s"]) for r in rows[a:b]])
        e=np.array([[float(r[f"j{j}_ref"])-float(r[f"j{j}_pos"]) for j in range(1,7)] for r in rows[a:b]])*1e3
        k=np.abs(e).argmax(0)
        print(f"  {m:11s} {t[0]:6.1f}-{t[-1]:6.1f}s  max mrad " + " ".join(f"j{j+1} {e[k[j],j]:+6.1f}@{t[k[j]]-t[0]:4.1f}" for j in range(4)))
