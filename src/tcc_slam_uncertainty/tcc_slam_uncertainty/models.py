"""Modelos puros, sem ROS. Tempo de cada sensor = timestamp original.
Perfil fenomenologico; nao simula fisica optica, vibracao estrutural ou atrito.
"""
import math
import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def sinc(x):
    return math.sin(x)/x if abs(x)>1e-9 else 1.0


def normalize_ranges(ranges, rmin, rmax):
    """Conservative common representation: only finite obstacle returns;
    all missing, saturated or out-of-range beams are unknown (NaN).
    Keep the unmodified scan separately for auditing.
    """
    a = np.asarray(ranges, dtype=np.float64)
    return np.where(np.isfinite(a) & (a >= rmin) & (a < rmax), a, np.nan)


def validate_profile(p):
    if p.get('versao') != 'adverso_v1':
        raise ValueError('Versao de perfil desconhecida')
    for section in ('lidar','imu','odometry'):
        if any(not isinstance(v,(float,int)) or not math.isfinite(v) or v<0 for v in p[section].values()):
            raise ValueError(f'Parametro nao finito ou negativo: {section}')
    l,i,o = (p[k] for k in ('lidar','imu','odometry'))
    if not 0<=l['dropout_probability']<=1 or not 0<l['effective_range_factor']<=1:
        raise ValueError('Probabilidade/alcance invalido')
    if not 0<i['vibration_frequency_hz']<25:
        raise ValueError('Vibracao deve ser abaixo de Nyquist da IMU nominal (50 Hz)')
    if not (o['wheel_separation_m']>0 and 0<o['slip_duration_min_s']<=o['slip_duration_max_s'] and 0<=o['slip_min']<=o['slip_max'] and o['slip_mean_interval_s']>0):
        raise ValueError('Parametros de slip invalidos')
    return p


class LidarModel:
    def __init__(self, cfg, rng):
        self.cfg,self.rng=cfg,rng
        self.stats={'scans':0,'eligible':0,'dropout':0,'attenuated':0,'out_of_range':0,'noise_n':0,'noise_sum':0.,'noise_sq_sum':0.}

    def apply(self,ranges,rmin,rmax):
        rmin,rmax=float(rmin),float(rmax)
        effective=rmax*self.cfg['effective_range_factor']
        if not 0<=rmin<effective<=rmax or not math.isfinite(rmax):
            raise ValueError('Alcances LiDAR invalidos')
        a=np.asarray(ranges,dtype=np.float64)
        b=a.copy()
        # NaN significa retorno desconhecido; nao criar obstaculo no limite
        # artificial. +inf original (sem retorno) fica +inf, com range_max menor.
        valid=np.isfinite(a)&(a>=rmin)&(a<rmax)
        far=valid&(a>=effective)
        b[far]=np.nan
        eligible=valid&~far
        ids=np.flatnonzero(eligible)
        # Fixed draw count per scan: same beam indices share random draws
        # even when eligible returns differ between trajectories.
        noise=self.rng.normal(0,self.cfg['range_noise_std_m'],len(a))[ids]
        lost=self.rng.random(len(a))[ids]<self.cfg['dropout_probability']
        noisy=a[ids]+noise
        outside=(noisy<rmin)|(noisy>=effective)
        b[ids]=np.where(lost|outside,np.nan,noisy)
        # Retornos finitos no maximo nominal indicam alcance censurado, nao hit.
        b[np.isfinite(a)&(a>=rmax)]=np.nan
        self.stats['scans']+=1
        self.stats['eligible']+=len(ids)
        self.stats['dropout']+=int(lost.sum())
        self.stats['attenuated']+=int(far.sum())
        self.stats['out_of_range']+=int((outside&~lost).sum())
        self.stats['noise_n']+=len(noise)
        self.stats['noise_sum']+=float(noise.sum())
        self.stats['noise_sq_sum']+=float(np.dot(noise,noise))
        return b,effective


class ImuModel:
    def __init__(self,cfg,rng):
        self.cfg,self.rng=cfg,rng
        self.phases=rng.uniform(0,2*np.pi,(2,3))
        self.bias=rng.normal(0,cfg['angular_bias_std_rad_s'],3)
        self.origin=None

    def apply(self,t,a,w):
        if self.origin is None: self.origin=t
        c=self.cfg
        arg=2*np.pi*c['vibration_frequency_hz']*(t-self.origin)+self.phases
        a=np.asarray(a)+c['acceleration_amplitude_m_s2']*np.sin(arg[0])+self.rng.normal(0,c['acceleration_noise_std_m_s2'],3)
        w=np.asarray(w)+c['angular_amplitude_rad_s']*np.sin(arg[1])+self.bias+self.rng.normal(0,c['angular_noise_std_rad_s'],3)
        return a,w


class OdomModel:
    def __init__(self,cfg,rng):
        self.cfg,self.rng=cfg,rng
        self.scale=1+rng.normal(cfg['wheel_scale_bias'],cfg['wheel_scale_std'],2) # R,L
        if np.any(self.scale<=0): raise ValueError('Escala de roda nao positiva')
        self.last_t=None; self.last_pose=None; self.pose=None
        self.event=None; self.next_start=None; self.events=[]

    def _slip_integral(self,t0,t1):
        """Integral da escala adicional por roda; pondera fronteiras de eventos."""
        add=np.zeros(2); c=self.cfg
        while True:
            if self.event is None:
                if self.next_start>=t1: break
                start=float(self.next_start)
                end=start+float(self.rng.uniform(c['slip_duration_min_s'],c['slip_duration_max_s']))
                self.event={'start_s':start,'end_s':end,'wheel':int(self.rng.integers(0,2)), 'extra':float(self.rng.uniform(c['slip_min'],c['slip_max']))}
                self.events.append(dict(self.event))
            e=self.event
            overlap=max(0.,min(t1,e['end_s'])-max(t0,e['start_s']))
            add[e['wheel']]+=overlap*e['extra']
            if e['end_s']>t1: break
            self.next_start=e['end_s']+float(self.rng.exponential(c['slip_mean_interval_s']))
            self.event=None
        return add/(t1-t0)

    def apply(self,t,pose):
        """Reintegra incrementos SE(2), preservando origem e movimento nulo.
        pose=(x,y,yaw); saida=(pose perturbada, vx, vy, wz).
        """
        t=float(t); pose=np.asarray(pose,dtype=float)
        if not math.isfinite(t) or not np.all(np.isfinite(pose)): raise ValueError('Odometria nao finita')
        if self.last_t is None:
            self.last_t=t; self.last_pose=pose.copy(); self.pose=pose.copy()
            self.next_start=t+float(self.rng.exponential(self.cfg['slip_mean_interval_s']))
            return self.pose.copy(),np.zeros(3)
        dt=t-self.last_t
        if dt<0: raise ValueError('Retrocesso do timestamp odometrico')
        if dt==0: return None
        dtheta=wrap(pose[2]-self.last_pose[2]); mid=self.last_pose[2]+dtheta/2
        dx,dy=pose[:2]-self.last_pose[:2]
        # Log SE(2) no referencial da base (preserva componente lateral residual).
        ds=(dx*math.cos(mid)+dy*math.sin(mid))/sinc(dtheta/2)
        lateral=(-dx*math.sin(mid)+dy*math.cos(mid))/sinc(dtheta/2)
        b=self.cfg['wheel_separation_m']
        dr,dl=(np.array([ds+b*dtheta/2,ds-b*dtheta/2])*(self.scale+self._slip_integral(self.last_t,t)))
        s=(dr+dl)/2; turn=(dr-dl)/b
        mid_out=self.pose[2]+turn/2; h=sinc(turn/2)
        self.pose=np.array([self.pose[0]+h*(s*math.cos(mid_out)-lateral*math.sin(mid_out)),
                            self.pose[1]+h*(s*math.sin(mid_out)+lateral*math.cos(mid_out)),wrap(self.pose[2]+turn)])
        self.last_t=t; self.last_pose=pose.copy()
        return self.pose.copy(),np.array([s/dt,lateral/dt,turn/dt])


def make_models(profile,seed):
    validate_profile(profile)
    streams=[np.random.default_rng(s) for s in np.random.SeedSequence(int(seed)).spawn(3)]
    return LidarModel(profile['lidar'],streams[0]),ImuModel(profile['imu'],streams[1]),OdomModel(profile['odometry'],streams[2])
