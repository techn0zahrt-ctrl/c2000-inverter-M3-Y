#!/usr/bin/env python3
# NOTE: provenance/reproducibility script. It reads a locally-held, plaintext, owned
# OEM image and local helper modules (paths below are the author's working dirs), so it
# is not runnable from this repo as-is. The generated output is committed in ../data/.
"""Read-only extraction of the M3DU (DIR image, CPU2) NTC lookup tables.
Source: out/dir_m3_proper_swapped.bin (plaintext C28x image, cal island LZSS-expanded by tools/calram.py).
Produces CSV + C macro text in the project's temp_meas.h format (12-bit counts, descending, fixed step).
"""
import sys, csv, math
sys.path.insert(0,'/workspace/m3du_fw/tools'); sys.path.insert(0,'/workspace/m3du_fw/sensors')
from lut import tab
SC={'T1':lambda y:y*200.0,'T2':lambda y:y*150.0,'T3':lambda y:y*330.0-50.0,'T4':lambda y:y*150.0,'T5':lambda y:y*150.0}
AD={'T1':(0x14796,0x34),'T2':(0x1486a,0x26),'T3':(0x14906,0x26),'T4':(0x149a2,0x25),'T5':(0x14a3a,0x24)}
out={}
for n,(a,l) in AD.items():
    rows=[]
    for x,y in tab(a,l):
        f=x/2**28            # ADC fraction 0..1 of full scale (raw16/65536)
        rows.append((round(SC[n](y/2**28),3), f, f*4096.0))
    out[n]=rows
with open('/workspace/m3du_fw/CONTRIB_c2000_M3Y/data/oem_ntc_luts.csv','w',newline='') as fh:
    w=csv.writer(fh); w.writerow(['table','idx','temp_C','adc_fraction','counts12'])
    for n,rows in out.items():
        for i,(t,f,c) in enumerate(rows): w.writerow([n,i,t,'%.6f'%f,'%.2f'%c])
def macro(name,rows,tmin,tmax,step):
    import numpy as np
    T=[r[0] for r in rows][::-1]; C=[r[2] for r in rows][::-1]
    vals=[]; t=tmin
    while t<=tmax+1e-9:
        vals.append(min(4095,int(round(float(np.interp(t,T,C)))))); t+=step
    return vals
if __name__=='__main__':
    print('TESLA_M3_NTC_A (T5) -40..140/5', macro('A',out['T5'],-40,140,5))
    print('TESLA_M3_NTC_B (T2=T3) -40..150/5', macro('B',out['T2'],-40,150,5))
    print('TESLA_M3_NTC_HOT (T1) -40..220/5', macro('H',out['T1'],-40,220,5))
    print('52K replacement 0..100/10', macro('A',out['T5'],0,100,10))
    print('T4 0..100/10', macro('A',out['T4'],0,100,10))
