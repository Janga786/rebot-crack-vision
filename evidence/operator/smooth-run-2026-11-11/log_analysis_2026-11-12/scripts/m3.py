import sys, os, numpy as np
from crackvision import gravity_model as gm
np.set_printoptions(linewidth=250, suppress=True)
R=os.path.expanduser('~/rebot_setup/runs/')
n,t0,t1=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]); step=float(sys.argv[4]) if len(sys.argv)>4 else 0.25
run=gm.load_run(R+n+'.csv'); t=run['t']
for tt in np.arange(t0,t1,step):
    i=np.searchsorted(t,tt)
    print('%.2f %-10s seg%2d ref %s err mrad %s vel %s tq %s ff %s'%(t[i],run['mode'][i],run['seg'][i],np.round(run['ref'][i,:6],4),np.round((run['ref'][i,:6]-run['pos'][i,:6])*1e3,1),np.round(run['vel'][i,:6],3),np.round(run['torq'][i,:6],2),np.round(run['ff'][i,:6],2)))
