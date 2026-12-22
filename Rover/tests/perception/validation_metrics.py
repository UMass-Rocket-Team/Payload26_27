"""Offline geometry matching and wall-time resource samples for F experiments."""
import time
import numpy as np
import psutil

# Diagnostic only: ~2-degree horizontal spacing is 70 mm at 2 m and
# 175 mm at 5 m. Larger radii can merge unrelated surfaces; never adopted here.
SUPPORT_VARIANTS=[(.02,2),(.04,2),(.04,3),(.08,2),(.18,2)]


def matches(points,entry,tolerance=.005):
    """Known collision volume +5 mm, excluding ambiguous floor band Z<=5 mm."""
    p=np.asarray(points).reshape(-1,3);local=p-np.array(entry['center'])
    c,s=np.cos(entry['yaw_rad']),np.sin(entry['yaw_rad'])
    local=local@np.array([[c,-s,0],[s,c,0],[0,0,1]])
    if entry['shape']=='box':inside=(np.abs(local)<=np.array(entry['size'])/2+tolerance).all(axis=1)
    else:inside=np.linalg.norm(local,axis=1)<=entry['radius']+tolerance
    return inside&(p[:,2]>.005)&np.isfinite(p).all(axis=1)


def distribution(values):
    a=np.asarray(values,dtype=float)
    if not a.size:return dict(count=0,mean=None,median=None,p95=None,max=None)
    return dict(count=len(a),mean=float(np.mean(a)),median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(a.max()))


class Resources:
    """Descendant CPU in percent of one core; RSS sums can double count sharing."""
    def __init__(self,pid):
        self.root=psutil.Process(pid);self.known={};self.rows=[];self.last=0.
        self.observer=psutil.Process();self.observer.cpu_percent()
        psutil.cpu_percent()

    def sample(self,sim_ns,force=False):
        now=time.monotonic()
        if not force and now-self.last<.5:return
        self.last=now;processes=[]
        try:children=[self.root,*self.root.children(recursive=True)]
        except psutil.Error:children=[]
        for proc in children:
            try:
                identity=(proc.pid,proc.create_time())
                if identity not in self.known:self.known[identity]=proc;proc.cpu_percent()
                sample=dict(pid=proc.pid,start_time=identity[1],name=proc.name(),
                            command=proc.cmdline(),cpu_percent_one_core=self.known[identity].cpu_percent(),
                            rss_bytes=proc.memory_info().rss)
                processes.append(sample)
            except psutil.Error:continue
        self.rows.append(dict(monotonic_ns=time.monotonic_ns(),sim_ns=sim_ns,
                              host_cpu_percent=psutil.cpu_percent(),processes=processes,
                              observer_cpu_percent_one_core=self.observer.cpu_percent(),
                              observer_rss_bytes=self.observer.memory_info().rss))

    def summary(self,start_ns,end_ns):
        rows=[r for r in self.rows if start_ns<=r['sim_ns']<=end_ns]
        total_cpu=[sum(p['cpu_percent_one_core'] for p in r['processes']) for r in rows]
        total_rss=[sum(p['rss_bytes'] for p in r['processes']) for r in rows]
        by_process={}
        for row in rows:
            for p in row['processes']:
                by_process.setdefault(str(p['pid']),dict(name=p['name'],command=p['command'],samples=[]))['samples'].append(
                    [row['monotonic_ns']/1e9,p['cpu_percent_one_core'],p['rss_bytes']])
        for p in by_process.values():
            a=np.array(p.pop('samples'));t=a[:,0]-a[0,0]
            p.update(cpu_percent_one_core=distribution(a[:,1]),rss_bytes=distribution(a[:,2]),
                     rss_trend_bytes_per_wall_s=float(np.polyfit(t,a[:,2],1)[0]) if len(a)>2 else None)
        return dict(samples=len(rows),process_cpu_percent_one_core=distribution(total_cpu),
                    summed_rss_bytes=distribution(total_rss),host_cpu_percent=distribution([r['host_cpu_percent'] for r in rows]),
                    observer_cpu_percent_one_core=distribution([r['observer_cpu_percent_one_core'] for r in rows]),
                    observer_rss_bytes=distribution([r['observer_rss_bytes'] for r in rows]),
                    by_process=by_process,
                    convention='One-core CPU: 100% is one logical core; RSS may double count shared pages. Observer excluded. Short-run trends are not leak tests.')
