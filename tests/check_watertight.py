# Independent check: welds vertices by position, then counts open, non-manifold and wrongly oriented edges.
# Usage: python tests/check_watertight.py model.glb [more.glb]. Needs NumPy; does not use any code of this project.
import json,struct,sys,numpy as np
for p in sys.argv[1:]:
    b=open(p,'rb').read();n=struct.unpack('<I',b[12:16])[0];j=json.loads(b[20:20+n]);B=b[28+n:]
    T=0;ac=0;co=0;ters=0
    for m in j['meshes']:
        for q in m['primitives']:
            def al(i):
                a=j['accessors'][i];v=j['bufferViews'][a['bufferView']];o=v.get('byteOffset',0)+a.get('byteOffset',0);t={5126:'f4',5125:'u4',5123:'u2'}[a['componentType']];k={'SCALAR':1,'VEC3':3}[a['type']]
                return np.frombuffer(B,t,a['count']*k,o).reshape(-1,k)
            P=al(q['attributes']['POSITION']);I=al(q['indices']).ravel();_,u=np.unique(P.round(7),axis=0,return_inverse=True);F=u.ravel()[I].reshape(-1,3)
            dj=(F[:,0]==F[:,1])|(F[:,1]==F[:,2])|(F[:,0]==F[:,2]);F=F[~dj].astype('i8');T+=len(F)
            E=np.concatenate([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]);N=E.max()+1;yon=E[:,0]*N+E[:,1];s=np.sort(E,1);_,c=np.unique(s[:,0]*N+s[:,1],return_counts=True);ac+=(c==1).sum();co+=(c>2).sum();_,c=np.unique(yon,return_counts=True);ters+=(c>1).sum()
    print(p.split('/')[-1],'triangles',T,'open edges',ac,'non-manifold edges',co,'orientation conflicts',ters,'images',[(i.get('mimeType')) for i in j.get('images',[])])
