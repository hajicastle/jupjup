"""Laptop: plot endpoint errors from copied results (not a trajectory)."""
import argparse,csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

def main():
    p=argparse.ArgumentParser();p.add_argument('folder',type=Path);a=p.parse_args()
    with (a.folder/'results.csv').open() as f:rows=[r for r in csv.DictReader(f) if r['status']=='OK']
    if not rows:raise SystemExit('No valid experiments')
    for field,scale,ylabel,name in [('position_error_m',100,'Position error (cm)','position_error'),('heading_error_wrapped_deg',1,'Final heading error (deg)','heading_error')]:
        names=list(dict.fromkeys(r['test'] for r in rows));data=[[float(r[field])*scale for r in rows if r['test']==n] for n in names]
        fig,ax=plt.subplots(figsize=(max(7,len(names)*1.2),4.5));ax.boxplot(data);ax.set_xticks(range(1,len(names)+1),names,rotation=30,ha='right');ax.set_ylabel(ylabel);ax.grid(axis='y',alpha=.3);fig.tight_layout();fig.savefig(a.folder/(name+'.png'),dpi=160);plt.close(fig)
    fig,ax=plt.subplots(figsize=(6,6))
    for n in dict.fromkeys(r['test'] for r in rows):
        g=[r for r in rows if r['test']==n];ax.scatter([100*float(r['error_x_m']) for r in g],[100*float(r['error_y_m']) for r in g],label=n)
    ax.axhline(0,color='gray');ax.axvline(0,color='gray');ax.set_aspect('equal',adjustable='datalim');ax.set_xlabel('Forward error (cm)');ax.set_ylabel('Left error (cm)');ax.legend();fig.tight_layout();fig.savefig(a.folder/'endpoint_error.png',dpi=160);plt.close(fig)
if __name__=='__main__':main()
