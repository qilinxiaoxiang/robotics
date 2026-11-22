"""Section stiffness/strength retained when a part's core prints sparse. Section plane y=c of a world-frame STL; print layers are
planes of constant world x (wing: front face x -45 down). A pixel prints solid if, along z in its layer row, it is within the wall
band of the outline, or along x within the shell (conservative: line distances >= in-plane distances). Core pixels get E factor f.
Retained = I_eff/I_solid about each centroidal axis (transformed section); stress at the outer fibre scales by its inverse."""
import sys, json
import numpy as np, trimesh
from shapely.geometry import Polygon, MultiPolygon
from shapely.ops import unary_union
from matplotlib.path import Path as MPath
stl=sys.argv[1]; ys=[float(v) for v in sys.argv[2].split(',')]
m=trimesh.load(stl,force='mesh')
H=0.05
def section(y):
    s=m.section(plane_origin=[0,y,0],plane_normal=[0,1,0])
    p2,T=s.to_2D(to_2D=np.array([[1,0,0,0],[0,0,1,0],[0,-1,0,0],[0,0,0,1]],float))  # local (x,z)
    return unary_union([pp for pp in p2.polygons_full])
def analyse(poly,wall,shell=0.6,f=0.2):
    minx,minz,maxx,maxz=poly.bounds
    X,Z=np.meshgrid(np.arange(minx,maxx,H)+H/2,np.arange(minz,maxz,H)+H/2,indexing='ij')
    pts=np.c_[X.ravel(),Z.ravel()]
    inside=np.zeros(len(pts),bool)
    geoms=poly.geoms if isinstance(poly,MultiPolygon) else [poly]
    for g in geoms:
        ins=MPath(np.array(g.exterior.coords)).contains_points(pts)
        for h in g.interiors: ins&=~MPath(np.array(h.coords)).contains_points(pts)
        inside|=ins
    I=inside.reshape(X.shape)
    nw=int(round(wall/H)); ns=int(round(shell/H))
    def band(A,n,axis):
        # pixel within n pixels of an outside pixel along axis
        out=~A; b=np.zeros_like(A)
        for k in range(1,n+1):
            b|=np.roll(out,k,axis)|np.roll(out,-k,axis)
        # edges of the array count as outside
        return b
    pad=np.pad(I,((ns+1,ns+1),(nw+1,nw+1)))
    solid=(band(pad,nw,1)|band(pad,ns,0))&pad
    solid=solid[ns+1:-ns-1,nw+1:-nw-1]
    core=I&~solid
    Ew=np.where(solid,1.0,np.where(core,f,0.0))
    def props(E):
        A=E.sum()*H*H; cx=(E*X).sum()/E.sum(); cz=(E*Z).sum()/E.sum()
        return A,((E*(Z-cz)**2).sum()*H*H),((E*(X-cx)**2).sum()*H*H)
    A0,Ix0,Iz0=props(I.astype(float)); A1,Ix1,Iz1=props(Ew)
    return dict(area=round(A0,1),core_frac=round(core.sum()/I.sum(),3),A=round(A1/A0,3),I_about_x=round(Ix1/Ix0,3),I_about_z=round(Iz1/Iz0,3))
out={}
for y in ys:
    p=section(y)
    out[y]={f'walls{w}':{fname:analyse(p,ww,f=fv) for fname,fv in (('core40',0.2),('core15',0.07),('empty',0.0))} for w,ww in ((4,1.77),(6,2.67))}
print(json.dumps(out,indent=1))
