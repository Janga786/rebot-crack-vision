import csv, sys
name=sys.argv[1]; j=sys.argv[2]; t0=float(sys.argv[3]); t1=float(sys.argv[4]); step=int(sys.argv[5])
rows=[r for r in csv.DictReader(open(name)) if t0<=float(r["t_s"])<=t1]
print("==",name.split("/")[-1],j)
for r in rows[::step]:
    print(f"  t {float(r['t_s']):6.2f} {r['mode']:10s} ref {float(r[j+'_ref']):+.4f} pos {float(r[j+'_pos']):+.4f} err {1e3*(float(r[j+'_ref'])-float(r[j+'_pos'])):+6.1f} vel {float(r[j+'_vel']):+.3f} ff {float(r[j+'_ff']):+.2f} torq {float(r[j+'_torq']):+.2f}")
