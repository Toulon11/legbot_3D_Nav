"""Version-neutral batch math. Evidence and task ownership remain in the map.

CUDA is optional in auto mode. One background warm-up per process prevents
context/JIT initialization from blocking a map commit or an odometry callback.
"""
from collections import OrderedDict
from contextlib import contextmanager
import hashlib
from copy import deepcopy
import importlib.util
from pathlib import Path
import threading
import time
import numpy as np


class _Device:
    lock = threading.Lock()
    started = False
    ready = False
    error = ''
    cp = None
    module = None

    @classmethod
    def warm(cls, wait=False):
        with cls.lock:
            if not cls.started:
                cls.started = True
                cls.thread = threading.Thread(target=cls._initialize, daemon=False, name='pct-cuda-warmup')
                cls.thread.start()
        if wait:
            cls.thread.join()
        return cls.ready

    @classmethod
    def finish_warmup(cls):
        """Join existing work before an embedded process unloads CUDA.

        This does not start CUDA, change readiness or run in map callbacks.
        A non-daemon worker also makes normal Python shutdown wait safely.
        """
        with cls.lock:
            worker=getattr(cls,'thread',None)
        if worker is not None and worker is not threading.current_thread():worker.join()

    @classmethod
    def _initialize(cls):
        try:
            import cupy as cp
            if cp.cuda.runtime.getDeviceCount() < 1:
                raise RuntimeError('no CUDA device')
            source = Path(__file__).with_name('batch_costs.cuh').read_text()
            module = cp.RawModule(code=source, options=('--std=c++11', '--fmad=false'))
            module.compile()
            for name in ('features', 'relief', 'inflate', 'hard'):
                module.get_function(name)
            cp.zeros(1).sum().get()
            cls.cp,cls.module=cp,module
            # CuPy primitives also compile lazily. Warm representative dtypes
            # here before publishing ready, not in the first observation callback.
            from .fixed_layer_map import MapSettings
            warm=BatchCompute(MapSettings(compute_backend='cpu'))
            warm.mode='cuda';warm._use_cuda=lambda size,threshold:True
            warm.group_points(np.zeros((64,3),np.float32),[0.,0.],.1)
            warm.reduce_stops(np.zeros(64,np.int8),np.array([0,32,64],np.int64))
            warm.field_of_view(np.zeros((8,3)),np.repeat(np.eye(3)[None],8,axis=0),
                               np.ones((16,3)),.15)
            cp.cuda.get_current_stream().synchronize()
            warm.pool.free_all_blocks()
            cls.ready=True
        except Exception as error:
            cls.error = str(error)


# Only derived fields are ever written back. Surface IDs stay int64 on CPU.
FIELDS = ('G', 'C', 'C_clear', 'interval_node', 'measured', 'q', 'm', 'gx', 'gy',
          'feature_valid', 'flat', 'passage_cost', 'relief_cost', 'terrain_cost',
          'inflated_terrain_cost', 'terrain_inflation_reference', 'solid', 'unknown',
          'hard', 'solid_hard', 'unknown_hard')


class BatchCompute:
    @staticmethod
    def close():
        _Device.finish_warmup()

    def __init__(self, settings):
        self.settings = settings
        self.mode = settings.compute_backend
        self.lock = threading.RLock()
        self.cache = OrderedDict()
        self.cache_bytes = 0
        self.pool = None
        self.stats = dict(cpu_batches=0, cuda_batches=0, uploaded_bytes=0, downloaded_bytes=0,
                          cache_hits=0, failures=0, last_error='', phases={}, totals={})
        if self.mode != 'cpu' and importlib.util.find_spec('cupy') is not None:
            _Device.warm(wait=self.mode == 'cuda')
        if self.mode == 'cuda' and not _Device.ready:
            raise RuntimeError('pct_cuda_unavailable: ' + (_Device.error or 'CuPy is not installed'))

    def report(self):
        with self.lock:
            return dict(deepcopy(self.stats), requested=self.mode, cuda_ready=_Device.ready,
                        cuda_error=_Device.error, cache_bytes=self.cache_bytes)

    def _use_cuda(self, size, threshold):
        return (size*96 < self.settings.gpu_memory_mb*1024*1024//2 and
                self.mode != 'cpu' and _Device.ready and (self.mode == 'cuda' or size >= threshold))

    @contextmanager
    def _allocation(self, gpu):
        if not gpu:
            yield
            return
        with self.lock:
            if self.pool is None:
                self.pool=_Device.cp.cuda.MemoryPool()
                self.pool.set_limit(size=self.settings.gpu_memory_mb*1024*1024)
            with _Device.cp.cuda.using_allocator(self.pool.malloc):yield

    def _record(self, task, start, gpu=False, **values):
        with self.lock:
            self.stats['cuda_batches' if gpu else 'cpu_batches'] += 1
            phases = self.stats['phases']
            phases[task] = dict(total_ms=1000*(time.perf_counter()-start), backend='cuda' if gpu else 'cpu', **values)
            total=self.stats['totals'].setdefault(task,dict(calls=0,cuda_calls=0,total_ms=0.,device_ms=0.))
            total['calls']+=1;total['cuda_calls']+=int(gpu);total['total_ms']+=phases[task]['total_ms']
            for field in ('device_ms','pack_ms','upload_and_assemble_ms','download_ms','commit_ms'):
                total[field]=total.get(field,0.)+values.get(field,0.)

    def _failed(self, error):
        self.stats['failures'] += 1
        self.stats['last_error'] = str(error)
        if self.mode == 'cuda':
            raise RuntimeError('pct_cuda_batch_failed: ' + str(error)) from error

    def group_points(self, points, origin, resolution):
        """Stable within-column order is part of incremental fusion semantics."""
        start = time.perf_counter()
        gpu = self._use_cuda(len(points), self.settings.gpu_min_points)
        xp = _Device.cp if gpu else np
        try:
            with self._allocation(gpu):
                p = xp.asarray(points[:, :2], dtype=xp.float64)
                xy = xp.floor((p-xp.asarray(origin))/resolution+.5).astype(xp.int64)
                # Include input position as the final tie-breaker; never reorder Z hits.
                order = xp.lexsort(xp.stack((xp.arange(len(points)), xy[:, 1], xy[:, 0])))
                sorted_xy = xy[order]
                starts = xp.r_[xp.array([0]), xp.flatnonzero(xp.any(sorted_xy[1:] != sorted_xy[:-1], axis=1))+1]
                keys = sorted_xy[starts]
                boundaries = xp.r_[starts, xp.array([len(points)])]
                result = (xy, keys, order, boundaries)
                if gpu:
                    result = tuple(x.get() for x in result)
            self._record('group_points', start, gpu, points=len(points))
            return result
        except Exception as error:
            if not gpu:raise
            self._failed(error)
            # Re-enter the CPU algorithm without changing the selected backend.
            xy=np.floor((points[:, :2].astype(float)-origin)/resolution+.5).astype(np.int64)
            keys, inv=np.unique(xy,axis=0,return_inverse=True)
            return xy,keys,np.argsort(inv,kind='stable'),np.r_[0,np.cumsum(np.bincount(inv))]

    def reduce_stops(self, states, offsets):
        """Segmented missing/unsafe counts over CPU-confirmed physical supports."""
        start=time.perf_counter();gpu=self._use_cuda(len(states),self.settings.gpu_min_stop_items)
        xp=_Device.cp if gpu else np
        try:
            with self._allocation(gpu):
                a=xp.asarray(states);at=xp.asarray(offsets[:-1])
                missing=xp.add.reduceat((a==1).astype(xp.int32),at)
                unsafe=xp.add.reduceat((a==2).astype(xp.int32),at)
                out=xp.stack((unsafe,missing),axis=1)
                if gpu:out=out.get()
            self._record('check_stops',start,gpu,items=len(states),stops=len(offsets)-1)
            return out
        except Exception as error:
            if not gpu:raise
            self._failed(error)
            return np.stack((np.add.reduceat((states==2).astype(np.int32),offsets[:-1]),
                             np.add.reduceat((states==1).astype(np.int32),offsets[:-1])),axis=1)

    def field_of_view(self, origins, matrices, targets, margin):
        start=time.perf_counter();items=len(origins)*len(targets)
        gpu=self._use_cuda(items,self.settings.gpu_min_query_items);xp=_Device.cp if gpu else np
        def compute(xp):
            delta=xp.asarray(targets)[None,:,:]-xp.asarray(origins)[:,None,:]
            # Matrices contain world-to-mounted-lidar rotations.
            rotations=xp.asarray(matrices)
            local=(delta[:,:,0,None]*rotations[:,None,0,:]+
                   delta[:,:,1,None]*rotations[:,None,1,:]+
                   delta[:,:,2,None]*rotations[:,None,2,:])
            sx,sy,sz=local[:,:,0],local[:,:,1],local[:,:,2]
            az=xp.arctan2(sy,sx);el=xp.arctan2(sz,xp.hypot(sx,sy))
            dist=xp.sqrt(sx*sx+sy*sy+sz*sz);s=self.settings
            mask=((xp.abs(az)<=s.ground_lidar_horizontal_half_angle)&
                    (el>=s.ground_lidar_elevation_min)&(el<=s.ground_lidar_elevation_max)&
                    (dist>0)&(dist>=s.ground_lidar_min_range+margin)&
                    (dist<=s.ground_lidar_max_range-margin))
            near=((xp.abs(xp.abs(az)-s.ground_lidar_horizontal_half_angle)<1e-9)|
                  (xp.abs(el-s.ground_lidar_elevation_min)<1e-9)|
                  (xp.abs(el-s.ground_lidar_elevation_max)<1e-9)|
                  (xp.abs(dist-s.ground_lidar_min_range-margin)<1e-9)|
                  (xp.abs(dist-s.ground_lidar_max_range+margin)<1e-9)).any(axis=1)
            return mask,near
        try:
            with self._allocation(gpu):
                out=compute(xp)
                if gpu:out=tuple(x.get() for x in out)
            self._record('field_of_view',start,gpu,items=items)
            return out
        except Exception as error:
            if not gpu:raise
            self._failed(error);return compute(np)

    def occlusion_filter(self, origins, targets, mask, model, dependencies=None):
        """Batch open-ray/occupied-interval intersections on a bounded snapshot.

        This is a cheap rejection filter. Accepted views still use the public
        scalar validation/cache, including its exact dependency records.
        """
        at,which=np.nonzero(mask);count=len(at)
        if not count or not self._use_cuda(count,self.settings.gpu_min_query_items):return mask
        start=time.perf_counter();s=self.settings;cp=_Device.cp
        a=np.asarray(origins)[at];b=np.asarray(targets)[which]
        xy=np.floor((np.vstack((a[:,:2],b[:,:2]))-[s.origin_x,s.origin_y])/s.resolution+.5).astype(int)
        low,high=xy.min(axis=0)-1,xy.max(axis=0)+1
        area=int(np.prod(high-low+1))
        if self.mode=='auto' and area>count*4:return mask
        if area>200000:return mask
        columns=[];offsets=[0];bands=[]
        for x in range(low[0],high[0]+1):
            for y in range(low[1],high[1]+1):
                if (x,y) not in model.map.columns:continue
                values=model.column_blockers((x,y))
                if values:columns.append((x,y));bands.extend(values);offsets.append(len(bands))
        if not columns:return mask
        try:
            with self._allocation(True):
                args=(cp.asarray(a),cp.asarray(b),np.int32(count),
                      cp.asarray(columns,dtype=cp.int32),cp.asarray(offsets,dtype=cp.int32),
                      cp.asarray(bands,dtype=cp.float64),np.int32(len(columns)),
                      np.float64(s.origin_x),np.float64(s.origin_y),np.float64(s.resolution),
                      np.float64(s.surface_noise_tolerance+1e-7))
                out=cp.empty(count,dtype=cp.int32)
                _Device.module.get_function('occluded')(((count+127)//128,),(128,),(*args,out))
                blocked=out.get()
            result=mask.copy();result[at[blocked>0],which[blocked>0]]=False
            if dependencies is not None:
                # Rejected views must reopen when their actual blocking wall changes.
                # Record only a blocking column per rejected ray, not the bounding box.
                for column in np.unique(blocked[blocked>0])-1:
                    dependencies[columns[column]]=tuple(bands[offsets[column]:offsets[column+1]])
            self._record('occlusion',start,True,rays=count,columns=len(columns))
            return result
        except Exception as error:
            self._failed(error);return mask

    def update_costs(self, native, blocks, size, base, ground, options, lower, upper, neighbors):
        start=time.perf_counter();s=self.settings
        # Neighbour evidence has no destination when this cut owns no cells.
        # Keep the native empty-result contract without growing a large halo.
        if not blocks and not base and not ground:
            out=native(blocks,size,base,ground,options,lower,upper,set())
            self._record('costs',start,False,seed_cells=0,skipped_empty_cut=True)
            return out
        seeds=base|ground|neighbors
        if (not seeds or any((x//size,y//size) not in blocks for x,y in seeds) or
                not self._use_cuda(len(seeds),s.gpu_min_cost_cells) or
                max(s.traversability_kernel_size//2+1,s.inflation_kernel_size//2,
                    int(np.ceil((s.robot_radius+s.safety_margin)/s.resolution+.5)))>=size):
            out=native(blocks,size,base,ground,options,lower,upper,neighbors)
            self._record('costs',start,False,seed_cells=len(seeds));return out
        # Keep CPU buffers untouched until all kernels and device copies succeed.
        try:
            with self.lock:
                out=self._cuda_costs(blocks,size,base,ground,lower,upper,neighbors)
            self._record('costs',start,True,seed_cells=len(seeds),**out.pop('timing'))
            return out
        except Exception as error:
            self.cache.clear();self.cache_bytes=0
            self._failed(error)
            out=native(blocks,size,base,ground,options,lower,upper,neighbors)
            self._record('costs',start,False,seed_cells=len(seeds),fallback=str(error));return out

    def _cuda_costs(self, blocks, b, base, ground, lower, upper, neighbors):
        cp=_Device.cp;s=self.settings;limit=s.gpu_memory_mb*1024*1024
        # Two tile rings cover feature, relief, inflation and footprint halos.
        tiles={(x//b,y//b) for x,y in base|ground|neighbors}
        selected=sorted({(x+dx,y+dy) for x,y in tiles for dx in range(-2,3) for dy in range(-2,3)
                         if (x+dx,y+dy) in blocks})
        n=len(selected)*b*b
        if n*23*8*4>limit:raise MemoryError('GPU cost batch exceeds configured memory budget')
        if self.pool is None:
            self.pool=cp.cuda.MemoryPool();self.pool.set_limit(size=limit)
        packed_at=time.perf_counter();index={k:i for i,k in enumerate(selected)}
        adjacency=np.asarray([[index.get((x+dx,y+dy),-1) for dx in (-1,0,1) for dy in (-1,0,1)]
                              for x,y in selected],np.int32)
        masks=np.zeros((3,len(selected),b,b),np.int32)
        for j,keys in enumerate((base,ground,neighbors)):
            for x,y in keys:
                at=index.get((x//b,y//b))
                if at is not None:masks[j,at,x%b,y%b]=1
        params=np.asarray([s.resolution,s.robot_radius,s.safety_margin,s.slope_max,s.step_max,
            s.minimum_clearance,s.desired_clearance,s.standable_ratio,s.relief_update_threshold,
            s.terrain_update_threshold,s.inflation_update_threshold],np.float64)
        packed=[]
        for tile in selected:
            block=blocks[tile]
            host=np.stack([block[name].astype(float) for name in FIELDS]+
                [a[tile]['G'] if tile in a else np.full((b,b),np.nan) for a in (lower,upper)])
            stamp=hashlib.blake2b(host.tobytes(),digest_size=16).digest()
            key=(id(block),tile);packed.append((key,host,stamp,self.cache.get(key)))
        pack_ms=1000*(time.perf_counter()-packed_at)
        arrays=[];uploaded=0;hits=0
        with cp.cuda.using_allocator(self.pool.malloc):
            transfer_begin,transfer_end=cp.cuda.Event(),cp.cuda.Event();transfer_begin.record()
            for key,host,stamp,entry in packed:
                if entry is not None and entry[0]==stamp:device=entry[1];hits+=1
                else:device=cp.asarray(host);uploaded+=host.nbytes
                self.cache[key]=(stamp,device);self.cache.move_to_end(key)
                arrays.append(device)
            data=cp.stack(arrays,axis=1).reshape(23,n)
            seed=cp.asarray(masks.reshape(3,n));adj=cp.asarray(adjacency);p=cp.asarray(params)
            uploaded+=masks.nbytes+adjacency.nbytes+params.nbytes
            work=cp.zeros((8,n),dtype=cp.int32)
            transfer_end.record();transfer_end.synchronize()
            upload_ms=cp.cuda.get_elapsed_time(transfer_begin,transfer_end)
            args=(data,seed,work,adj,p,np.int32(b),np.int32(len(selected)),
                  np.int32(s.traversability_kernel_size//2),np.int32(s.inflation_kernel_size//2))
            begin,end=cp.cuda.Event(),cp.cuda.Event();begin.record()
            for name in ('features','relief','inflate','hard'):
                _Device.module.get_function(name)(((n+127)//128,),(128,),args)
            end.record();end.synchronize()
            device_ms=cp.cuda.get_elapsed_time(begin,end)
            download_at=time.perf_counter()
            # Keep geometry/evidence on the host. Only changed-capable derived
            # fields and the four CPU-consumed flag planes cross the bus.
            output=data[5:len(FIELDS)].get().reshape(len(FIELDS)-5,len(selected),b,b)
            flags=cp.concatenate((work[:1],work[5:]),axis=0).get().reshape(4,len(selected),b,b)
            download_ms=1000*(time.perf_counter()-download_at)
            committed=[data[:,i*b*b:(i+1)*b*b].reshape(23,b,b).copy() for i in range(len(selected))]
            cp.cuda.get_current_stream().synchronize()
        # Atomic with respect to the map owner's existing write lock.
        commit_at=time.perf_counter()
        changed=set();counts={};names=('measured_surface_cells','solid_cells','unknown_inflated_cells',
            'safe_cells','unassessed_gradient_cells','low_clearance_cells')
        try:
            from _legbot_layer_kernels import commit_cost_batch
        except ImportError:
            commit_cost_batch=None
        if commit_cost_batch is not None:
            result=commit_cost_batch({tile:blocks[tile] for tile in selected},b,selected,output,flags,
                {tile for i,tile in enumerate(selected) if masks[0,i].any()},s.minimum_clearance)
            changed,counts=result['changed'],result['counts']
        for i,tile in enumerate(selected):
            block=blocks[tile]
            if commit_cost_batch is None:
                for j,name in enumerate(FIELDS[5:]):block[name]=output[j,i]
                for x,y in np.argwhere(flags[0,i]):changed.add((tile[0]*b+int(x),tile[1]*b+int(y)))
            if commit_cost_batch is None and (masks[0,i].any() or flags[0,i].any()):
                finite=np.isfinite(block['G'])
                counts[tile]=dict(zip(names,map(int,(finite.sum(),block['solid'].sum(),
                    (finite&block['hard']).sum(),(finite&~block['unknown']&~block['solid']&~block['hard']&
                     (block['inflated_terrain_cost']>=0)&(block['inflated_terrain_cost']<=20)).sum(),
                    (finite&~block['feature_valid']).sum(),(finite&(block['C']-block['G']<s.minimum_clearance)).sum()))))
            # Cache the exact post-commit payload, including adjacent-cut G.
            key=(id(block),tile);payload=packed[i][1].copy()
            payload[5:len(FIELDS)]=output[:,i]
            stamp=hashlib.blake2b(payload.tobytes(),digest_size=16).digest()
            self.cache[key]=(stamp,committed[i])
        # Bound retained neighborhood caches independently of process-wide CuPy.
        self.cache_bytes=sum(v[1].nbytes for v in self.cache.values())
        while self.cache_bytes>limit//4 and self.cache:
            _,entry=self.cache.popitem(last=False);self.cache_bytes-=entry[1].nbytes
        self.stats['uploaded_bytes']+=uploaded;self.stats['downloaded_bytes']+=output.nbytes+flags.nbytes
        self.stats['cache_hits']+=hits
        updated=ground|neighbors
        features=updated|{(x+dx,y+dy) for x,y in updated for dx,dy in ((1,0),(-1,0),(0,1),(0,-1))}
        return dict(changed=changed,counts=counts,work=dict(base_cells=len(base),feature_cells=len(features),
            terrain_cells=int(flags[1].sum()),inflation_cells=int(flags[2].sum()),hard_cells=int(flags[3].sum())),
            timing=dict(device_ms=device_ms,pack_ms=pack_ms,upload_and_assemble_ms=upload_ms,
                        download_ms=download_ms,commit_ms=1000*(time.perf_counter()-commit_at),
                        tiles=len(selected),uploaded_bytes=uploaded))
