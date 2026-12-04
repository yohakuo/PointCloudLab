"""Traceable binary PCD export; concatenation only, no claimed surface fusion."""
from pathlib import Path
import numpy as np

EXPORT_DTYPE=np.dtype([(k,'<f4') for k in ('x','y','z','normal_x','normal_y','normal_z')]+[('rgb','<u4'),('original_rgb','<u4'),('alpha','u1'),('has_alpha','u1'),('has_normal','u1'),('source_id','u1'),('original_row','<u4')])

def read_binary_pcd(path):
    lines=[]
    with Path(path).open('rb') as s:
        while True:
            b=s.readline()
            if not b:raise ValueError('incomplete PCD header')
            line=b.decode('ascii').strip();lines.append(line)
            if line.startswith('DATA '):break
        offset=s.tell()
    h={x.split()[0]:x.split()[1:] for x in lines if x and not x.startswith('#')}
    if h['DATA']!=['binary'] or any(int(c)!=1 for c in h['COUNT']):raise ValueError('binary scalar PCD required')
    typ={'F':'f','I':'i','U':'u'};dt=np.dtype([(n,'<'+typ[t]+size) for n,t,size in zip(h['FIELDS'],h['TYPE'],h['SIZE'])]);count=int(h['POINTS'][0])
    if Path(path).stat().st_size!=offset+count*dt.itemsize:raise ValueError('PCD payload/count mismatch')
    return np.memmap(path,dtype=dt,mode='r',offset=offset,shape=(count,))


def write_binary_pcd_subset(parent, destination, indices):
    """Copy selected native binary PCD records without changing their fields."""
    parent, destination = Path(parent), Path(destination)
    lines = []
    with parent.open('rb') as stream:
        while True:
            raw = stream.readline()
            if not raw: raise ValueError('incomplete PCD header')
            line = raw.decode('ascii').rstrip('\r\n')
            lines.append(line)
            if line.startswith('DATA '):
                if line != 'DATA binary': raise ValueError('uncompressed binary PCD required')
                break
        header = {x.split()[0]: x.split()[1:] for x in lines if x and not x.startswith('#')}
        stride = sum(int(size) * int(count) for size, count in zip(header['SIZE'], header['COUNT']))
        count = int(header['POINTS'][0])
        records = np.fromfile(stream, dtype=np.uint8)
    if records.size != count * stride: raise ValueError('PCD payload length disagrees with header')
    rows = np.asarray(indices, dtype=np.int64)
    if rows.ndim != 1 or np.any(rows < 0) or np.any(rows >= count): raise ValueError('invalid subset rows')
    selected = records.reshape(count, stride)[rows]
    revised = [f'WIDTH {len(rows)}' if line.startswith('WIDTH ') else
               'HEIGHT 1' if line.startswith('HEIGHT ') else
               f'POINTS {len(rows)}' if line.startswith('POINTS ') else line for line in lines]
    with destination.open('xb') as stream:
        stream.write(('\n'.join(revised) + '\n').encode('ascii'))
        selected.tofile(stream)
    if read_binary_pcd(destination).tobytes() != selected.tobytes():
        raise RuntimeError('subset binary field roundtrip failed')

def read_binary_ply(path):
    types={'float':'f4','double':'f8','uchar':'u1','char':'i1','uint':'u4','int':'i4','ushort':'u2','short':'i2'};props=[];count=None
    with Path(path).open('rb') as s:
        if s.readline().strip()!=b'ply':raise ValueError('not PLY')
        while True:
            line=s.readline()
            if not line:raise ValueError('incomplete PLY')
            p=line.decode('ascii').split()
            if not p:continue
            if p[0]=='format' and p[1]!='binary_little_endian':raise ValueError('little-endian PLY required')
            if p[0]=='element':
                if p[1]!='vertex':raise ValueError('non-vertex element not supported')
                count=int(p[2])
            if p[0]=='property':props.append((p[2],'<'+types[p[1]]))
            if p[0]=='end_header':break
        offset=s.tell()
    dt=np.dtype(props)
    if count is None or Path(path).stat().st_size!=offset+count*dt.itemsize:raise ValueError('PLY payload/count mismatch')
    return np.memmap(path,dtype=dt,mode='r',offset=offset,shape=(count,))

def convert_coarse(raw,rows=None):
    if set(raw.dtype.names)!=set(('x','y','z','rgb')):raise ValueError('unhandled coarse field: explicit mapping required')
    rows=np.arange(len(raw),dtype=np.uint32) if rows is None else np.asarray(rows,np.uint32)
    q=raw[rows];out=np.zeros(len(q),dtype=EXPORT_DTYPE)
    for k in ('x','y','z'):out[k]=q[k]
    for k in ('normal_x','normal_y','normal_z'):out[k]=np.nan
    out['rgb']=out['original_rgb']=q['rgb'];out['original_row']=rows
    return out

def convert_fine(raw,transform,chunk=250000):
    from .transforms import validate_rigid_transform
    if transform is None or not validate_rigid_transform(transform)['valid']:raise ValueError('explicit rigid metric INSPIRE -> FAST transform required')
    if set(raw.dtype.names)!=set(('x','y','z','nx','ny','nz','red','green','blue','alpha')):raise ValueError('unhandled fine attributes: explicit mapping required')
    out=np.zeros(len(raw),dtype=EXPORT_DTYPE)
    for start in range(0,len(raw),chunk):
        stop=min(start+chunk,len(raw));q=raw[start:stop];o=out[start:stop]
        xyz=np.column_stack([q[k] for k in ('x','y','z')]).astype(float)*.001
        n=np.column_stack([q[k] for k in ('nx','ny','nz')]).astype(float)
        moved=xyz@transform[:3,:3].T+transform[:3,3];rotated=n@transform[:3,:3].T
        for i,k in enumerate(('x','y','z')):o[k]=moved[:,i]
        for i,k in enumerate(('normal_x','normal_y','normal_z')):o[k]=rotated[:,i]
        o['rgb']=o['original_rgb']=(q['red'].astype(np.uint32)<<16)|(q['green'].astype(np.uint32)<<8)|q['blue'].astype(np.uint32)
        o['alpha']=q['alpha'];o['has_alpha']=1;o['has_normal']=np.isfinite(n).all(1)&(np.linalg.norm(n,axis=1)>0);o['source_id']=1;o['original_row']=np.arange(start,stop,dtype=np.uint32)
    return out

def write_pcd(path,blocks,*,colours=None):
    """Optional per-block display RGB override preserves original_rgb and every other field."""
    if any(b.dtype!=EXPORT_DTYPE for b in blocks):raise ValueError('canonical export schema required')
    names=list(EXPORT_DTYPE.names);dtypes=[EXPORT_DTYPE.fields[k][0] for k in names];count=sum(len(b) for b in blocks)
    header=['# PCD diagnostic export; FAST native map frame; units m; no deletion or resampling','VERSION 0.7',
        'FIELDS '+' '.join(names),'SIZE '+' '.join(str(t.itemsize) for t in dtypes),'TYPE '+' '.join({'f':'F','u':'U','i':'I'}[t.kind] for t in dtypes),
        'COUNT '+' '.join('1' for _ in names),f'WIDTH {count}','HEIGHT 1',f'POINTS {count}','DATA binary']
    with Path(path).open('xb') as s:
        s.write(('\n'.join(header)+'\n').encode('ascii'))
        for j,block in enumerate(blocks):
            for start in range(0,len(block),250000):
                q=block[start:start+250000]
                if colours is not None:q=q.copy();q['rgb']=int(colours[j])
                q.tofile(s)
    return {'points':count,'point_stride_bytes':EXPORT_DTYPE.itemsize,'fields':names,'display_rgb_override':colours is not None}
