import csv, sys, numpy as np
for name in sys.argv[1:]:
    rows=[r for r in csv.DictReader(open(name)) if r["mode"]=="path"]
    t=np.array([float(r["t_s"]) for r in rows])
    e=np.array([[float(r[f"j{j}_ref"])-float(r[f"j{j}_pos"]) for j in range(1,7)] for r in rows])*1e3
    ref=np.array([[float(r[f"j{j}_ref"]) for j in range(1,7)] for r in rows])
    print("==",name.split("/")[-1], "path", t[0], "->", t[-1])
    for j in range(4):
        k=np.abs(e[:,j]).argmax()
        print(f"  j{j+1} max {e[k,j]:+.1f} mrad at t={t[k]:.2f} s (ref {ref[k,j]:+.3f} rad)")
    # windows of 3 s: rms per joint
    for a in range(0,36,3):
        m=(t>=t[0]+a)&(t<t[0]+a+3)
        if m.any(): print(f"   t+{a:2d}-{a+3:2d}s rms j1 {e[m,0].std():4.1f}|{np.abs(e[m,0]).max():4.1f} j2 {np.sqrt((e[m,1]**2).mean()):4.1f} j3 {np.sqrt((e[m,2]**2).mean()):4.1f} j4 {np.sqrt((e[m,3]**2).mean()):4.1f}   (j1 shown as sd|max)")
