import csv, sys
for name in sys.argv[1:]:
    rows=list(csv.DictReader(open(name)))
    k0=next(i for i,r in enumerate(rows) if r["mode"]=="path")
    t0=float(rows[k0]["t_s"])
    print("==",name.split("/")[-1], "path starts", t0)
    for dt in (3,4,5,6,7,7.5,8,8.5,9,9.5,10.5,11.5):
        r=min(rows[k0:], key=lambda r: abs(float(r["t_s"])-t0-dt))
        s=f"  +{dt:4.1f}s {r['mode'][:5]:5s}"
        for j in ("j2","j3","j4"):
            s+=f" | {j} ref {float(r[j+'_ref']):+.3f} err {1e3*(float(r[j+'_ref'])-float(r[j+'_pos'])):+6.1f} vel {float(r[j+'_vel']):+.2f} ff {float(r[j+'_ff']):+6.2f} tq {float(r[j+'_torq']):+6.2f}"
        print(s)
