#!/usr/bin/env python3
"""Auditoria offline dos detectores e da odometria (pilotos, mapas 1 e 2).

Apenas bags MCAP nao comprimidas, CDR little-endian do proprio TCC.
Ground truth e SDF sao usados somente para avaliar as observacoes.
Nao inicia ROS nem altera os dados gravados.
"""
import argparse
import csv
import subprocess
import zipfile,struct,math,collections,ast,types,pathlib,xml.etree.ElementTree as ET
import numpy as np
ROOT=pathlib.Path(__file__).resolve().parents[1]
DETECTOR_REL='src/tcc_slam_bringup/scripts/landmark_detector.py'
def records(buf):
 p=0
 while p+9<=len(buf):
  op,n=struct.unpack_from('<BQ',buf,p);p+=9
  if p+n>len(buf):raise ValueError('Registro MCAP truncado')
  yield op,buf[p:p+n];p+=n
def string(b,p):
 n,=struct.unpack_from('<I',b,p);p+=4
 return b[p:p+n].decode(errors='replace'),p+n
def read(z,n):
 ch={};data=collections.defaultdict(list)
 def inner(buf):
  for op,b in records(buf):
   if op==4:
    cid,_=struct.unpack_from('<HH',b);ch[cid]=string(b,4)[0]
   if op==6:
    comp,p=string(b,28);n,=struct.unpack_from('<Q',b,p)
    if comp:raise ValueError('MCAP comprimido nao suportado: '+comp)
    inner(b[p+8:p+8+n])
   if op==5:
    cid,=struct.unpack_from('<H',b);t=ch.get(cid)
    if t in ['/scan','/raw/scan','/ekf/pose_at_update','/odom','/raw/odom','/ground_truth/odom','/landmark_observations']:
     data[t].append(b[22:])
 raw=z.read(n)
 if raw[:8]!=b'\x89MCAP0\r\n' or raw[-8:]!=b'\x89MCAP0\r\n':raise ValueError('MCAP invalido: '+n)
 inner(raw[8:-8]);return data
class CDR:
 def __init__(self,b):
  if b[:2]!=b'\x00\x01':raise ValueError('Esperado CDR little-endian')
  self.b=b;self.p=4
 def take(self,f):
  s=struct.calcsize('<'+f);self.p+=(-(self.p-4))%s;v=struct.unpack_from('<'+f,self.b,self.p)[0];self.p+=s;return v
 def str(self):
  n=self.take('I');s=self.b[self.p:self.p+n-1].decode();self.p+=n;return s
 def header(self):return self.take('i')+self.take('I')/1e9,self.str()
def pose(b,odom=True):
 c=CDR(b);t,f=c.header()
 if odom:c.str()
 v=[c.take('d') for _ in range(7)]
 return t,*v[:2],math.atan2(2*(v[6]*v[5]+v[3]*v[4]),1-2*(v[4]**2+v[5]**2))
def obs(b):
 c=CDR(b);t,f=c.header();[c.take('d') for _ in range(12)];v=[]
 for _ in range(c.take('I')):v.append((c.take('d'),c.take('d'),c.take('d'),c.take('i')))
 return t,v
def scan(b):
 c=CDR(b);t,f=c.header()
 a0,amax,da,tinc,st,rmin,rmax=[c.take('f') for _ in range(7)]
 n=c.take('I'); rr=np.frombuffer(b,dtype='<f4',count=n,offset=c.p).astype(float)
 return t,types.SimpleNamespace(angle_min=a0,angle_max=amax,angle_increment=da,range_min=rmin,range_max=rmax,ranges=rr)
def pose_interp(rows,t):
 ts=rows[:,0];i=np.searchsorted(ts,t)
 if i==0:return rows[0,1:]
 if i==len(rows):return rows[-1,1:]
 a,b=rows[i-1],rows[i]
 if b[0]==a[0]:return a[1:]
 w=(t-a[0])/(b[0]-a[0]);r=a[1:]+w*(b[1:]-a[1:]);r[2]=a[3]+w*math.remainder(b[3]-a[3],2*math.pi);return r
def load_detector(source):
 tree=ast.parse(source);cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='LandmarkDetector')
 methods={'fit_line','split_lines','get_clusters','line_intersection','evaluate_corner','detect_corners'}
 defs=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in methods]
 init=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='__init__')
 params={}
 for node in ast.walk(init):
  if isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute) and node.func.attr=='declare_parameter':
   params[ast.literal_eval(node.args[0])]=eval(compile(ast.Expression(node.args[1]),'<params>','eval'),{'math':math})
 cls.bases=[];cls.body=defs
 g={'np':np,'math':math};exec(compile(ast.Module(body=[cls],type_ignores=[]),'<landmark_detector>','exec'),g)
 C=g['LandmarkDetector'];C.get_parameter=lambda self,name:types.SimpleNamespace(value=params[name]);return C()
def map_corners(map_id):
 name='tcc_world.sdf' if map_id==1 else f'tcc_world_{map_id}.sdf'
 if map_id not in (1,2):raise ValueError('Auditoria geometrica limitada aos mapas piloto 1 e 2')
 root=ET.parse(ROOT/'src/tcc_slam_description/worlds'/name).getroot()
 pts=[]
 for m in root.findall('.//world/model'):
  if m.attrib['name']=='ground' or m.attrib['name'].startswith('wall'):continue
  b=m.find('.//collision/geometry/box/size')
  if b is None:continue
  x,y,z,rr,pp,aa=map(float,(m.findtext('pose') or '0 0 0 0 0 0').split())
  sx,sy,sz=map(float,b.text.split())
  for i in [-1,1]:
   for j in [-1,1]:
    dx,dy=i*sx/2,j*sy/2
    pts.append([x+math.cos(aa)*dx-math.sin(aa)*dy,y+math.sin(aa)*dx+math.cos(aa)*dy])
 # interior wall intersections (worlds 1-2 are 10x10)
 pts += [[x,y] for x in [-4.95,4.95] for y in [-4.95,4.95]]
 return np.asarray(pts)
def globalize(pts,p):
 if not len(pts):return np.empty((0,2))
 c,s=np.cos(p[2]),np.sin(p[2]);return np.asarray(pts)@np.array([[c,s],[-s,c]])+p[:2]
def eval_corners(pts,p,reference):
 if not len(pts):return (0,0)
 d=np.linalg.norm(globalize(pts,p)[:,None,:]-reference[None,:,:],axis=2).min(axis=1)
 return len(d),int(sum(d<=.20))


def sample(rows,ts):
 xy=np.column_stack([np.interp(ts,rows[:,0],rows[:,i]) for i in (1,2)])
 return np.column_stack([xy,np.interp(ts,rows[:,0],np.unwrap(rows[:,3]))])


def increments(p):
 dx,dy=np.diff(p[:,0]),np.diff(p[:,1])
 c,s=np.cos(p[:-1,2]),np.sin(p[:-1,2])
 return np.column_stack([c*dx+s*dy,-s*dx+c*dy,np.diff(p[:,2])])


def odometry_audit(data,gt,folder,experiment):
 od=np.array([pose(b) for b in data['/odom']])
 raw=np.array([pose(b) for b in data['/raw/odom']])
 ts=np.arange(max(gt[0,0],od[0,0],raw[0,0])+1,
              min(gt[-1,0],od[-1,0],raw[-1,0]),.1)
 a=increments(sample(gt,ts))
 moving=(np.linalg.norm(a[:,:2],axis=1)>.001)|(np.abs(a[:,2])>math.radians(.1))
 rows=[]
 for topic,series in [('/raw/odom',raw),('/odom',od)]:
  err=increments(sample(series,ts))-a
  for phase,mask in [('estacionario',~moving),('movimento',moving)]:
   e=err[mask]
   if not len(e):continue
   dist=np.linalg.norm(e[:,:2],axis=1)
   yaw=np.abs(e[:,2])
   rows.append({'piloto':folder,'experimento':experiment,'topico':topic,
    'fase':phase,'intervalos':len(e),
    'rmse_translacao_m':float(np.sqrt(np.mean(dist**2))),
    'rmse_angular_rad':float(np.sqrt(np.mean(yaw**2))),
    'p95_translacao_m':float(np.percentile(dist,95)),
    'p95_angular_rad':float(np.percentile(yaw,95))})
 return rows


def save_csv(path,rows):
 if not rows:raise ValueError('Nenhum experimento compativel encontrado')
 path=pathlib.Path(path)
 path.parent.mkdir(parents=True,exist_ok=True)
 with path.open('w',newline='',encoding='utf-8') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
  w.writeheader()
  w.writerows(rows)


def main():
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('zips',nargs='+',type=pathlib.Path)
 parser.add_argument('--baseline',required=True,
     help='Revisao Git anterior a correcao do detector.')
 parser.add_argument('--saida',type=pathlib.Path,required=True,
     help='Pasta para CSVs novos.')
 args=parser.parse_args()
 old_source=subprocess.check_output(
    ['git','show',f'{args.baseline}:{DETECTOR_REL}'], cwd=ROOT,text=True)
 new_source=(ROOT/DETECTOR_REL).read_text(encoding='utf-8')
 old,new=load_detector(old_source),load_detector(new_source)
 results,odom_results=[],[]
 for file in args.zips:
  with zipfile.ZipFile(file) as z:
   for n in z.namelist():
    if not(n.endswith('.mcap') and 'mtd_ekf_' in n):continue
    parts=n.split('/')
    exp=next(p for p in parts if p.startswith('exp_') and '_mtd_ekf_' in p)
    mid=int(exp.split('_map_')[1].split('_')[0])
    reference=map_corners(mid)
    data=read(z,n)
    gt=np.array([pose(b) for b in data['/ground_truth/odom']])
    odom_results.extend(odometry_audit(data,gt,file.stem,exp))
    obs_by_t={round(t,6):o for b in data['/landmark_observations']
                               for t,o in [obs(b)]}
    scores={k:collections.Counter() for k in ('anterior','corrigido')}
    mismatches=0
    for b in data['/scan']:
     t,s=scan(b)
     if round(t,6) not in obs_by_t:continue
     p=pose_interp(gt,t)
     for k,det in [('anterior',old),('corrigido',new)]:
      clusters=det.get_clusters(s)
      c=(det.detect_corners(clusters,[det.split_lines(cl) for cl in clusters])
         if k=='corrigido' else det.detect_corners(clusters))
      c=[pt for pt in c if max(s.range_min,.2)<=np.linalg.norm(pt)<=min(s.range_max,8)]
      count,good=eval_corners(c,p,reference)
      scores[k].update(scans=1,com_landmark=int(count>0),
       com_canto_compat=int(good>0),observacoes=count,compativeis=good)
      if k=='anterior':
       expected=obs_by_t[round(t,6)]
       expected_xy=np.array([[r*math.cos(a),r*math.sin(a)] for r,a,*_ in expected])
       if len(c)!=len(expected) or (len(c) and
           np.max(np.abs(np.array(c)-expected_xy))>1e-4):
        mismatches+=1
    for k,v in scores.items():
     results.append({'piloto':file.stem,'experimento':exp,'detector':k,
      **v,'reproducao_anterior_divergencias':mismatches})
    print(file.stem,exp,'divergencias baseline:',mismatches,
          {k:dict(v) for k,v in scores.items()},flush=True)
 save_csv(args.saida/'AUDITORIA_DETECTOR_EKF.csv',results)
 save_csv(args.saida/'AUDITORIA_ODOMETRIA_EKF.csv',odom_results)
 if any(x['reproducao_anterior_divergencias'] for x in results):
  raise SystemExit('Baseline nao reproduzida: revise a origem das bags e do codigo.')


if __name__=='__main__':
 main()
