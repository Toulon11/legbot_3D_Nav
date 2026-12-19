"""Incremental unknown-side frontiers over the owner's committed sparse map.

Only frontier membership, components and observer caches persist here. Map
cells stay in the owner; no dense map or second planning snapshot is created.
The owner updates this index before releasing its map commit lock.
"""
from dataclasses import dataclass, field
from collections import Counter, deque, defaultdict
import math
import time
from statistics import median
from bisect import bisect_left
import weakref
import numpy as np

SLICE_ID_STRIDE = 1 << 24

DIRECTIONS = tuple((x,y) for x in (-1,0,1) for y in (-1,0,1) if x or y)
NEIGHBORHOOD = ((0, 0),) + DIRECTIONS
EMPTY_WORK = dict(checked_columns=0,changed_frontier_layers=0,topology_changed_layers=0,
                  boundary_input_columns=0,relabelled_tiles=0,reclustered_layers=0,
                  component_fragments_visited=0,updated_clusters=0,observer_invalidated=0,
                  summaries_ms=0.,membership_ms=0.,clusters_ms=0.,update_ms=0.,
                  affected_clusters=0,component_nodes_visited=0,cluster_rebuilds=0,
                  local_connectivity_checks=0,local_connectivity_preserved=0,
                  physical_columns_checked=0,physical_clusters_updated=0,physical_tasks_ms=0.)
EMPTY_WORK.update(cluster_metadata_members=0,cluster_membership_writes=0,
                  cluster_delta_updates=0,fragment_members_processed=0,fragments_reused=0)
EMPTY_WORK.update(auxiliary_checked_sources=0,auxiliary_rejected_sources=0)


def frontier_return(orientation):
    """A return from a distinct underside cannot resolve the tread above it."""
    return orientation == 1


@dataclass(frozen=True)
class Boundary:
    height: float
    # Keep cut-specific support references; source_states reads current costs.
    sources: tuple
    layer: int | None = None


@dataclass(frozen=True)
class FloorAttempt:
    cluster: int
    floor: tuple
    members: dict
    local: set
    fast: bool = False
    failures: int = 0
    max_attempts: int = 2
    bounded_review: bool = False
    failed_small: bool = False
    tested_poses: frozenset = frozenset()
    resume_poses: tuple = ()
    local_search: bool = False
    rejected_poses: frozenset = frozenset()
    planned_pose: tuple | None = None
    xy_tolerance: float = .15

    @property
    def review(self):
        return self.failures > 0


@dataclass
class FloorViewSearch:
    cluster: int
    scope: tuple
    members: dict
    elapsed: float = 0.
    last_slice: int = 0
    rejected: set = field(default_factory=set)
    first_rejected: tuple | None = None
    blockers: list = field(default_factory=list)
    route_timeout: bool = False
    direction_center: tuple | None = None
    direction_poses: tuple | None = None
    direction_results: dict = field(default_factory=dict)
    parking_results: dict = field(default_factory=dict)
    tested_poses: set = field(default_factory=set)
    occluded_poses: set = field(default_factory=set)
    resume_poses: tuple = ()
    pose_limit: int | None = None
    band_search: bool = False
    band_scores: dict = field(default_factory=dict)
    band_diagnostics: dict = field(default_factory=dict)
    band_signature: object = None
    tolerance: float = .15
    compared_poses: set = field(default_factory=set)
    progress_signature: tuple | None = None
    progress_at: float = 0.
    no_progress_slices: int = 0
    deferred_until: float = 0.
    deferred_evidence: object = None
    deferred_base: tuple | None = None
    stationary_probe: object = None
    stationary_base: tuple | None = None
    prefiltered_count: int = 0
    batch_prepared_count: int = 0
    band_pass_rejected: set = field(default_factory=set)
    band_refined_poses: set = field(default_factory=set)

    def progress(self):
        return (self.direction_poses is not None,len(self.direction_poses or ()),
                len(self.tested_poses),len(self.direction_results),len(self.parking_results),
                len(self.rejected),len(self.occluded_poses),len(self.compared_poses),
                self.prefiltered_count,self.batch_prepared_count,len(self.band_pass_rejected))


class FrontierCluster(dict):
    """Observer positions are a query result, never eager map-commit work."""
    def __init__(self, index, **values):
        super().__init__(values)
        self._index = weakref.ref(index)

    def __getitem__(self, key):
        if key == 'observations':
            index = self._index()
            return index._observers(self['members'], completed=index._completed_near(self['members']))
        if key == 'completed':
            return self._index()._completed_near(self['members'])
        return super().__getitem__(key)


class SliceFrontiers:
    """Geometry and connected components owned by a single cut."""

    def __init__(self, mapping, layer, namespace, catalog):
        self._owner=weakref.ref(mapping)
        self._catalog=weakref.ref(catalog)
        self.layer=layer
        self.nodes={}
        self.by_column={}
        self.membership={}
        self.clusters={}
        self.safe_signatures={}
        self.frontier_inputs={}
        self.known_count=self.safe_count=0
        self.next_id=namespace
        self.revision=0
        self.last_work=dict(EMPTY_WORK)
        self.auxiliary_checked_sources=self.auxiliary_rejected_sources=0
        from .pct_frontier_components import FrontierComponents
        self.components=FrontierComponents(self, namespace)

    @property
    def map(self):
        return self._owner()

    def _summary(self, xy, cache):
        if xy in cache:
            return cache[xy]
        m=self.map;k=self.layer
        row=m.frontier_cell(k,xy)
        sources=[];safe=[]
        known=row is not None
        if known and not row['solid'] and 0<=row['terrain_cost']<=20:
            # A real non-obstacle ground seeds the boundary even when parking
            # here is blocked by the unknown neighbor's footprint inflation.
            # Observation poses and A* still use the full public safety cost.
            cost=m.frontier_cost(k,xy,row)
            if cost<=20 or not m.known_support_drop((k,*xy)):
                source=(k,float(row['G']),int(row['g_surface_id']),float(cost))
                sources.append(source)
                if 0<=cost<=20:
                    safe.append(source)
        obstacle=known and bool(row['solid'])
        result=(known,tuple(sources),tuple(safe),obstacle)
        cache[xy]=result
        return result

    def _boundaries(self, xy, cache):
        """Unknown next to a non-obstacle source passing the same-G check."""
        if self._summary(xy,cache)[0]:
            return {}
        sources=[]
        for dx,dy in DIRECTIONS:
            nx,ny=xy[0]+dx,xy[1]+dy
            _,nearby,_,obstacle=self._summary((nx,ny),cache)
            if obstacle:return {}
            sources.extend((nx,ny,h,sid) for _,h,sid,_ in nearby)
        return self._qualified_boundary(xy,sources)

    def _qualified_boundary(self, xy, sources):
        # Own-cut evidence is authoritative. An empty storage cell can also
        # have an independently measured adjacent tread in this XY column.
        if self.map.frontier_observed(self.layer,xy):return {}
        qualified=[]
        known_steps={}
        for entry in sources:
            self.auxiliary_checked_sources+=1
            height=entry[2]
            if height not in known_steps:
                known_steps[height]=self.map.frontier_step_observed(self.layer,xy,height)
            if known_steps[height]:continue
            if self.map.frontier_height_compatible(self.layer,xy,entry[:2],entry[2],entry[3]):
                qualified.append(entry)
            else:self.auxiliary_rejected_sources+=1
        sources=qualified
        if not sources:
            return {}
        # Auxiliary estimates never change G. Display height comes only from
        # the measured sources that survived this frontier qualification.
        return {(self.layer,*xy,(0,0,0)):Boundary(
            median(e[2] for e in sources),tuple(sorted(sources)),self.layer)}

    def source_states(self, key):
        """Read current costs from retained cut references, not stale copies."""
        return tuple(source+(self.map.frontier_cost(key[0],source[:2]),)
                     for source in self.nodes[key].sources)

    def neighbours(self, key):
        # Membership has one node per cut/XY. Within this cut clustering is
        # purely 8-connected; view-height metadata cannot split an edge.
        _,x,y,_=key
        for dx,dy in DIRECTIONS:
            yield from self.by_column.get((x+dx,y+dy),())

    def _drop_cluster(self, cid):
        cluster=self.clusters.pop(cid)
        self.changed_clusters.add(cid)
        for key in cluster['members']:self.membership.pop(key,None)
        return cluster

    def _refresh(self, cid, members, old=None, geometry=None, reuse_membership=False):
        """Preserve exact representatives while reusing unchanged ordered geometry.

        A cut normally has one member per XY. Its sorted geometry can be patched
        without sorting/repacking every Python member. Unusual duplicate-XY
        inputs retain the general physical-point deduplication below.
        """
        s=self.map.settings
        transform=(s.resolution,s.origin_x,s.origin_y)
        cached=old is not None and geometry is not None and getattr(old,'geometry_transform',None)==transform
        keys=getattr(old,'geometry_keys',None) if cached else None
        if keys is not None:
            removed=old['members']-members;added=members-old['members']
            # Many list insertions would make a large merge quadratic. Repack
            # dense changes in one sorted pass; this threshold changes no result.
            if (len(removed)+len(added)>max(32,len(keys)//16) or
                    any(len(self.by_column.get(key[1:3],()))!=1 for key in added)):keys=None
        if keys is not None:
            changed={key for key in (geometry & members)-added
                     if self.nodes[key].height!=old.geometry_xyz[
                         bisect_left(keys,key[1:3],key=lambda k:k[1:3]),2]}
            ordered=list(keys) if removed or added else keys
            removed_at=sorted(bisect_left(keys,key[1:3],key=lambda k:k[1:3]) for key in removed)
            for at in reversed(removed_at):del ordered[at]
            for key in sorted(added,key=lambda k:k[1:3]):
                ordered.insert(bisect_left(ordered,key[1:3],key=lambda k:k[1:3]),key)
            if removed or added:
                xyz=np.empty((len(ordered),3),dtype=float)
                old_keep=np.ones(len(keys),dtype=bool);old_keep[removed_at]=False
                new_keep=np.ones(len(ordered),dtype=bool)
                for key in added:new_keep[bisect_left(ordered,key[1:3],key=lambda k:k[1:3])]=False
                xyz[new_keep]=old.geometry_xyz[old_keep]
                for key in added:
                    at=bisect_left(ordered,key[1:3],key=lambda k:k[1:3])
                    xyz[at,:2]=np.asarray(key[1:3])*s.resolution+[s.origin_x,s.origin_y]
                    xyz[at,2]=self.nodes[key].height
            else:xyz=old.geometry_xyz.copy() if changed else old.geometry_xyz
            for key in changed:
                at=bisect_left(ordered,key[1:3],key=lambda k:k[1:3])
                xyz[at,2]=self.nodes[key].height
            keys=tuple(ordered)
        else:
            ordered=sorted(members,key=lambda k:(k[1],k[2]))
            unique=all(a[1]!=b[1] or a[2]!=b[2] for a,b in zip(ordered,ordered[1:]))
            physical=[(key[1],key[2],self.nodes[key].height) for key in ordered]
            if not unique:physical=sorted(set(physical))
            data=np.asarray(physical,dtype=float)
            xyz=data.copy();xyz[:,:2]=data[:,:2]*s.resolution+[s.origin_x,s.origin_y]
            keys=tuple(ordered) if unique else None
        retained=old is not None and old['members']==members
        if retained:tiles=old['tiles']
        elif reuse_membership and old is not None:
            tiles=old['tiles'] | {(k[1]//s.block_size,k[2]//s.block_size) for k in members-old['members']}
            for tile in {(k[1]//s.block_size,k[2]//s.block_size) for k in old['members']-members}:
                if not members.intersection(self.components.cells.get((self.layer,*tile),())):tiles.discard(tile)
        else:tiles={(key[1]//s.block_size,key[2]//s.block_size) for key in members}
        unchanged=cached and xyz is old.geometry_xyz
        if unchanged:
            frontier,cell,display=old['frontier'],old['cell'],old['display']
        else:
            at=int(np.argmin(np.linalg.norm(xyz-np.median(xyz,axis=0),axis=1)))
            frontier=xyz[at].tolist()
            cell=list(map(int,keys[at][1:3])) if keys is not None else data[at,:2].astype(int).tolist()
            display=xyz[np.linspace(0,len(xyz)-1,min(len(xyz),256),dtype=int)].tolist()
        cluster=FrontierCluster(self._catalog(),id=cid,members=old['members'] if retained else set(members),
            tiles=tiles,revision=self.revision,frontier=frontier,cell=cell,gain=len(xyz)*s.resolution,
            cells=len(xyz),display=display)
        cluster.geometry_keys=keys;cluster.geometry_xyz=xyz;cluster.geometry_transform=transform
        self.clusters[cid]=cluster
        # The generic merge/split path has dropped its old memberships. The
        # metadata/delta paths retain them and only write newly owned members.
        for key in members-old['members'] if reuse_membership else members:
            self.membership[key]=cid
        self.changed_clusters.add(cid)
        return 0 if unchanged else len(xyz)

    def update(self, changed_columns, boundary_kernel=None, force_columns=()):
        self.changed_clusters=set()
        self.stale_observers=set()
        shared=getattr(self.map,'radar_frontier_layer',None)
        if shared is not None and self.layer!=shared:
            # Retire pre-existing compatibility geometry once on activation.
            # Live queries resolve their cut references to the shared view.
            surfaces={(k,*xy,h) for xy,states in self.safe_signatures.items() for k,h,_,_ in states}
            heights={(*xy,h) for xy,states in self.safe_signatures.items() for _,h,_,_ in states}
            work,changed,_,_=self._replace_boundaries({xy:{} for xy in list(self.by_column)})
            self.safe_signatures.clear();self.frontier_inputs.clear()
            self.known_count=self.safe_count=0
            self.last_work=dict(EMPTY_WORK);self.last_work.update(work)
            return changed,surfaces,heights
        if not changed_columns:
            self.last_work=dict(EMPTY_WORK)
            return set(), set(), set()
        began=time.monotonic()
        self.revision=self._catalog().revision+1
        self.auxiliary_checked_sources=self.auxiliary_rejected_sources=0
        batch=getattr(self.map,'frontier_summaries',None)
        # The boundary pass reads a second 8-neighbour ring. Batch the same
        # summaries once; only real changed columns drive observer invalidation.
        cache={}
        if (batch is not None and getattr(self.map,'_interval_query_backend',None) is not None
                and getattr(self.map,'frontier_query_height',None) is not None):
            first=set(changed_columns)
            first.update((x+dx,y+dy) for x,y in changed_columns for dx,dy in DIRECTIONS)
            region=first | {(x+dx,y+dy) for x,y in first for dx,dy in DIRECTIONS}
            cache=batch(self.layer,region)
        observer_changes=set();observer_heights=set()
        boundary_dirty=set(force_columns)
        # Raw hits and soft costs do not necessarily alter a boundary. Compare
        # only the fields read by boundary checks before expanding the 3x3.
        for xy in changed_columns:
            known,sources,safe,obstacle=self._summary(xy,cache)
            previous_safe=self.safe_signatures.get(xy,())
            before_geometry={entry[:3] for entry in previous_safe}
            after_geometry={entry[:3] for entry in safe}
            if before_geometry!=after_geometry:
                observer_changes.update((entry[0],*xy,entry[1]) for entry in before_geometry^after_geometry)
                previous_safety={(entry[1],entry[2]) for entry in previous_safe}
                current_safety={(entry[1],entry[2]) for entry in safe}
                observer_heights.update((*xy,entry[0]) for entry in previous_safety^current_safety)
            if safe:self.safe_signatures[xy]=safe
            else:self.safe_signatures.pop(xy,None)
            auxiliary=self.map._column_frontier_signatures.get(xy,())
            column=self.map.columns.get(xy)
            occupied=column.obstacle_intervals if column is not None else ()
            signature=(known,tuple(entry[:3] for entry in sources),auxiliary,obstacle,occupied)
            previous_input=self.frontier_inputs.get(xy,(False,(),(),False,()))
            self.known_count+=int(known)-int(previous_input[0])
            self.safe_count+=len(safe)-len(previous_safe)
            if previous_input!=signature:
                boundary_dirty.add(xy)
                if any(signature):self.frontier_inputs[xy]=signature
                else:self.frontier_inputs.pop(xy,None)
        summaries_done=time.monotonic()
        columns=set(boundary_dirty)
        columns.update((x+dx,y+dy) for x,y in boundary_dirty for dx,dy in DIRECTIONS)
        replacements=self._boundary_batch(columns,cache,boundary_kernel)
        work,changed,topology,elapsed=self._replace_boundaries(replacements)
        self.last_work=dict(checked_columns=len(columns),changed_frontier_layers=len(changed),
            topology_changed_layers=len(topology),boundary_input_columns=len(boundary_dirty),
            summaries_ms=1000*(summaries_done-began),membership_ms=elapsed,
            clusters_ms=1000*(time.monotonic()-summaries_done)-elapsed,
            observer_invalidated=0, **work,update_ms=1000*(time.monotonic()-began))
        self.last_work.update(auxiliary_checked_sources=self.auxiliary_checked_sources,
                              auxiliary_rejected_sources=self.auxiliary_rejected_sources)
        return changed, observer_changes, observer_heights

    def _boundary_batch(self, columns, cache, kernel):
        if kernel is None or not columns:
            return {xy:self._boundaries(xy,cache) for xy in columns}
        neighbourhood=columns | {(x+dx,y+dy) for x,y in columns for dx,dy in DIRECTIONS}
        summaries={}
        for xy in neighbourhood:
            known,sources,_,obstacle=self._summary(xy,cache)
            if known:
                summaries[xy]=([(height,sid) for _,height,sid,_ in sources],True,obstacle)
        found=kernel(columns,summaries)
        replacements={xy:{} for xy in columns}
        for xy,groups in found.items():
            for height,sources in groups:
                replacements[xy].update(self._qualified_boundary(xy,sources))
        return replacements

    def _replace_boundaries(self, replacements):
        began=time.monotonic()
        changed=set();geometry=set();added=set();removed=set()
        for xy,fresh in replacements.items():
            old=self.by_column.get(xy,set())
            for key in old|fresh.keys():
                before,after=self.nodes.get(key),fresh.get(key)
                if before==after:continue
                changed.add(key)
                if before is None:added.add(key)
                if after is None:removed.add(key)
                if before is None or after is None or before.height!=after.height or before.sources!=after.sources:
                    geometry.add(key)
        # Adding a sheet can change the nearest-sheet match of existing nodes.
        # Recheck those local endpoints too, before replacing any node.
        edge_candidates=set(geometry)
        for key in geometry:
            for dx,dy in ((0,0),)+DIRECTIONS:
                edge_candidates.update(self.by_column.get((key[1]+dx,key[2]+dy),()))
        old_edges={key:set(self.neighbours(key)) if key in self.nodes else None for key in edge_candidates}
        old_clusters={self.membership[key] for key in geometry if key in self.membership}
        # A changed height invalidates only the fragment/cut candidate geometry.
        fragments = {(self.components.node_fragment[k], k[0]) for k in geometry
                     if k in self.components.node_fragment}
        self.stale_observers.update(fragments)
        for xy,fresh in replacements.items():
            for key in self.by_column.pop(xy,()):self.nodes.pop(key,None)
            self.nodes.update(fresh)
            if fresh:self.by_column[xy]=set(fresh)
        topology={key for key in edge_candidates if old_edges[key] !=
                  (set(self.neighbours(key)) if key in self.nodes else None)}
        self.components.replace(removed,added)
        membership_ms=1000*(time.monotonic()-began)
        work=self.components.update(topology,old_edges,geometry)
        # Heights can change without altering any edge. Refresh metadata only;
        # no component traversal or observer search is needed in that case.
        metadata_clusters=old_clusters|{self.membership[k] for k in geometry if k in self.membership}
        for cid in metadata_clusters:
            if cid in self.clusters and self.clusters[cid]['revision']!=self.revision:
                old=self.clusters[cid]
                work['cluster_metadata_members']+=self._refresh(cid,old['members'],old,geometry,True)
        return work,changed,topology,membership_ms

class FragmentLookup:
    def __init__(self, namespaces):
        self.namespaces=namespaces

    def get(self, fid, default=None):
        owner=self.namespaces.get(fid % SLICE_ID_STRIDE)
        return owner.fragments.get(fid,default) if owner is not None else default

    def __contains__(self, fid):
        return self.get(fid) is not None

    def __getitem__(self, fid):
        members=self.get(fid)
        if members is None:
            raise KeyError(fid)
        return members


class SliceComponentsView:
    def __init__(self, index):
        self._index=weakref.ref(index)
        self.by_namespace={}
        self.fragments=FragmentLookup(self.by_namespace)
        self.node_fragment=self

    def __getitem__(self, key):
        owner=self._index().slices[key[0]]
        return owner.components.node_fragment[key]

    def get(self, key, default=None):
        owner=self._index().slices.get(key[0])
        return owner.components.node_fragment.get(key,default) if owner else default

    def tile(self, key):
        return self._index().slices[key[0]].components.tile(key)


class FrontierIndex:
    """Read view and physical task history shared by all slice indexes."""

    source_states = SliceFrontiers.source_states

    def __init__(self, mapping, observation_radius=None):
        self._owner=weakref.ref(mapping)
        self.radius=mapping.settings.observation_search_radius if observation_radius is None else observation_radius
        self._next_namespace=1
        self.reset_geometry()
        from .pct_observation import ObservationModel
        self.observation_model=ObservationModel(mapping)
        self.completed_points=set()
        self.completed_views={}
        self.completed_tiles={}
        self.completion_revision=0
        self.floor_failures={}
        self.floor_local_failures={}
        # Physical boundary -> failed station disks. Component IDs and new
        # comparison cycles never reopen an unchanged failed station.
        self.floor_failed_views={}
        self.floor_blacklist={}
        self.floor_review_timeouts={}
        self.floor_failed_small={}
        self.floor_known_barriers={}
        self.floor_retired_routes={}
        self.floor_route_retirements={}
        self.floor_retirement_tiles=defaultdict(set)
        self._next_retirement=1
        self.floor_disconnected={}
        self.floor_retry_tiles=defaultdict(set)
        self.floor_retry_dependencies={}
        self.floor_seen_safe_ground={}
        self.floor_reopened=0
        # Notify the controller's longer-lived comparison too. Its negative
        # scope cache must not outlive the physical evidence that reopened us.
        self.floor_comparison_reopened=set()

    def reset_geometry(self):
        # Completed views and failure history are keyed by physical evidence.
        self.slices={}
        self.nodes={}
        self.by_column={}
        self.membership={}
        self.clusters={}
        self.components=SliceComponentsView(self)
        from .pct_frontier_observers import FrontierObservers
        self.observer_cache=FrontierObservers(self)
        self.floor_query_members={}
        self.floor_query=None
        self.floor_query_local=False
        self.floor_pending=None
        self.floor_view_searches={}
        self.floor_deferred_searches={}
        self.finished_floor_searches={}
        self.floor_view_slice=0
        self.query_scope=None
        self.query_visited={}
        self._physical_task_cache=({}, {}, {}, {})
        self._physical_column_edges={}
        self._physical_contacts={}
        self.duplicate_groups={}
        self.known_count=self.safe_count=0
        self.revision=getattr(self,'revision',0)
        self.last_work=dict(EMPTY_WORK)

    @property
    def map(self):
        return self._owner()

    def add_slice(self, k):
        namespace=self._next_namespace
        if namespace>=SLICE_ID_STRIDE:
            raise ValueError('pct_slice_namespace_limit')
        self._next_namespace+=1
        index = self.slices[k] = SliceFrontiers(self.map, k, namespace, self)
        self.components.by_namespace[namespace] = index.components
        return index

    def neighbours(self, key):
        return self.slices[key[0]].neighbours(key)

    def task_cluster(self, cid):
        tasks, _, aliases, _ = self.physical_tasks()
        # Callers holding a slice ID can resolve it to the same physical task.
        return tasks.get(aliases.get(cid,cid))

    def task_id(self, key):
        return self.physical_tasks()[2][self.membership[key]]

    def update(self, changed_columns, frontier_columns=None):
        """Serial diagnostic entry point for tests that directly alter cells."""
        columns = set(changed_columns) | set(frontier_columns or ())
        for xy in changed_columns:
            self.map._index_column_intervals(xy)
        results = [(index, index.update(columns)) for index in self.slices.values()] if columns else []
        self.commit(results)

    def commit(self, results):
        self.last_work=dict(EMPTY_WORK)
        if not results:
            return
        began=time.monotonic()
        invalidated=self.observer_cache.invalidated
        observer_changes=set()
        observer_heights=set()
        self.revision+=1
        changed_clusters=set()
        changed_columns=set()
        for index,(changed,surfaces,heights) in results:
            changed_columns.update(key[1:3] for key in changed)
            for key in changed:
                xy=key[1:3]
                if key in index.nodes:
                    self.nodes[key]=index.nodes[key]
                    self.by_column.setdefault(xy,set()).add(key)
                    self.membership[key]=index.membership[key]
                else:
                    self.nodes.pop(key,None)
                    self.membership.pop(key,None)
                    self.by_column[xy].discard(key)
                    if not self.by_column[xy]:
                        del self.by_column[xy]
            for cid in index.changed_clusters:
                previous=self.clusters.pop(cid,None)
                cluster=index.clusters.get(cid)
                if cluster:
                    self.clusters[cid]=cluster
                    reassigned=cluster['members'] if previous is None else cluster['members']-previous['members']
                    for key in reassigned:
                        if self.membership.get(key)!=cid:
                            changed_columns.add(key[1:3])
                        self.membership[key]=cid
            changed_clusters.update(index.changed_clusters)
            observer_changes.update(surfaces)
            observer_heights.update(heights)
            for key,value in index.last_work.items():
                self.last_work[key]+=value
            for observer in index.stale_observers:
                self.observer_cache.drop(observer)
        if changed_clusters or changed_columns:
            self._update_physical_tasks(changed_clusters,changed_columns)
        s=self.map.settings
        self._forget_completed(observer_heights,s.robot_radius+s.safety_margin+s.resolution)
        self.observer_cache.invalidate_surfaces(observer_changes)
        if self.floor_route_retirements:
            retirement_changes=observer_changes | {(k,x,y,0.) for k,x,y in self.map.geometry_changed}
            self._reopen_retired_routes(retirement_changes)
        self._reopen_floor_failures(observer_changes)
        self.known_count=sum(index.known_count for index in self.slices.values())
        self.safe_count=sum(index.safe_count for index in self.slices.values())
        self.last_work['observer_invalidated']=self.observer_cache.invalidated-invalidated
        self.last_work['slice_work_ms']=self.last_work['update_ms']
        self.last_work['commit_ms']=1000*(time.monotonic()-began)

    def _completed_near(self, members):
        """Completion ownership is spatial, independent of component IDs."""
        s=self.map.settings;b=s.block_size
        # A completed pose may lie outside the frontier's observer radius
        # yet still be within the revisit radius of a candidate inside it.
        half=math.ceil((self.radius+s.observation_revisit_radius)/s.resolution)
        lo=[min(k[axis] for k in members)-half for axis in (1,2)]
        hi=[max(k[axis] for k in members)+half for axis in (1,2)]
        points=set()
        for bx in range(lo[0]//b,hi[0]//b+1):
            for by in range(lo[1]//b,hi[1]//b+1):points.update(self.completed_tiles.get((bx,by),()))
        return sorted(points)

    def _watch_floor_failure(self, floor, key):
        xy=key[1:3]
        token=(xy,floor,self.nodes[key])
        if token in self.floor_retry_dependencies:return
        s=self.map.settings
        radius=self.radius+max(s.robot_radius+s.safety_margin,s.ground_lidar_min_range)+.15
        half=math.ceil(radius/s.resolution)
        x,y=xy;b=s.block_size
        tiles={(bx,by) for bx in range((x-half)//b,(x+half)//b+1)
               for by in range((y-half)//b,(y+half)//b+1)}
        self.floor_retry_dependencies[token]=tiles
        for tile in tiles:self.floor_retry_tiles[tile].add(token)

    def _reopen_floor_failures(self, changes):
        s=self.map.settings;b=s.block_size
        touched=defaultdict(list)
        for layer,x,y,height in changes:
            row=self.map.cell((layer,x,y))
            if row is None or row['unknown']:continue
            h=float(row['G'])
            seen=self.floor_seen_safe_ground.get((x,y),())
            if any(abs(h-old)<=s.surface_noise_tolerance+1e-7 for old in seen):continue
            if (row is not None and not row['unknown'] and
                    0<=self.map.planning_cost((layer,x,y))<=20 and
                    self.map.surface_observation.is_ground_source((x,y),int(row['g_surface_id']))):
                # A cut alias or a known cell returning below the cost limit
                # does not add coverage. Only newly available physical ground
                # can reopen nearby failures caused by missing observations.
                # Heights are values, not mutable task objects. Immutable
                # histories also stop long-lived map columns from adding a
                # tracked list to every garbage-collection traversal.
                self.floor_seen_safe_ground[x,y]=(*seen,h)
                for token in self.floor_retry_tiles.get((x//b,y//b),()):
                    touched[token].append((x,y,height))
        radius=self.radius+max(s.robot_radius+s.safety_margin,s.ground_lidar_min_range)+.15
        resumed=set()
        for token,points in touched.items():
            xy,floor,boundary=token
            if not any(math.hypot(x-xy[0],y-xy[1])*s.resolution<=radius and
                       abs(height-boundary.height)<=s.step_max+1e-7 for x,y,height in points):
                continue
            for table in (self.floor_failures,self.floor_local_failures,self.floor_failed_views,self.floor_blacklist,
                          self.floor_review_timeouts,self.floor_failed_small):
                records=table.get(xy)
                if records is None:continue
                matches=[record for record in records if self._same_boundary(boundary,record[1])]
                for record in matches:
                    if isinstance(records,dict):del records[record]
                    else:records.discard(record)
                if not records:table.pop(xy,None)
            for key in self.by_column.get(xy,()):
                if self._same_boundary(self.nodes[key],boundary):
                    resumed.add(self.task_id(key))
            for tile in self.floor_retry_dependencies.pop(token):
                self.floor_retry_tiles[tile].discard(token)
                if not self.floor_retry_tiles[tile]:del self.floor_retry_tiles[tile]
        for cid in resumed:
            self.clear_floor_view_search(cid)
            self.query_visited.pop(cid,None)
        self.floor_comparison_reopened.update(resumed)
        self.floor_reopened+=len(resumed)
        self.last_work['reopened_floor_clusters']=len(resumed)

    def floor_work_available(self, floor, selection_layer=None):
        # Ordinary-floor membership is defined by measured source heights,
        # not by the storage cut containing the current robot. A flat floor
        # can straddle a cut boundary without becoming two physical floors.
        for cluster in self.physical_tasks()[0].values():
            for key in cluster['members']:
                node=self.nodes[key]
                if (abs(node.height-floor[0])<=floor[1] and
                        any(abs(source[2]-floor[0])<=floor[1] for source in node.sources) and
                        not self._disconnected_on_floor(floor,key) and
                        not self._floor_records(self.floor_blacklist,floor,key) and
                        self._failure_count(floor,key)==0):
                    return True
        return False

    def _forget_completed(self, columns, radius):
        if not self.completed_points:return
        s=self.map.settings;b=s.block_size;span=math.ceil(radius/(b*s.resolution))+1
        candidates=set()
        for x,y,height in columns:
            px,py=s.origin_x+x*s.resolution,s.origin_y+y*s.resolution
            for bx in range(x//b-span,x//b+span+1):
                for by in range(y//b-span,y//b+span+1):
                    for point in self.completed_tiles.get((bx,by),()):
                        if abs(point[2]-height)<=s.step_max and math.hypot(point[0]-px,point[1]-py)<=radius:
                            candidates.add(point)
        # A neighbouring cut becoming safe or a cost moving is not itself
        # evidence that this completed view has changed. Recheck the actual
        # completed position against the current physical surface.
        remove=set()
        for point in candidates:
            check=self.map.point_safe_check(point,0.)
            if not check['ready'] or abs(check.get('ground_z',point[2])-point[2])>self.map.settings.surface_noise_tolerance:
                remove.add(point)
        for point in remove:
            self.completed_points.remove(point)
            self.completed_views.pop(point,None)
            x,y=self.map.indices(point);tile=(x//b,y//b)
            self.completed_tiles[tile].remove(point)
            if not self.completed_tiles[tile]:del self.completed_tiles[tile]
        if remove:self.completion_revision+=1

    def _observers(self, members, base=None, minimum_distance=0., completed=(), component=None,
                   window=None, deadline=None, continuation=None, floor=None, minimum_gain=1, physical=None,
                   connectivity=None, admission=None, rejected=(), ascent_limits=None,
                   direction_search=None, direction_deadline=None):
        return self.observer_cache.select(members,base,minimum_distance,completed,component,window,deadline,
                                          continuation,floor,minimum_gain,physical,connectivity,admission,
                                          rejected,ascent_limits,direction_search,direction_deadline)

    def complete(self, cid, revision, point):
        point=tuple(map(float,point))
        self.completed_points.add(point)
        self.completion_revision+=1
        x,y=self.map.indices(point);b=self.map.settings.block_size
        self.completed_tiles.setdefault((x//b,y//b),set()).add(point)
        # Completion is filtered spatially at query time. It never invalidates
        # safe map geometry, nor caches for another floor or a distant view.

    def begin_floor_attempt(self, cid):
        cluster=self.task_cluster(cid)
        if cluster is not None:
            cid=cluster['id']
        local=self.floor_query_members.get(cid)
        if not local or cluster is None or self.floor_query is None:return None
        floor,belongs,fast,failures,max_attempts,bounded_review=self.floor_query
        candidates=local if self.floor_query_local else cluster['members']
        probe=getattr(self,'floor_query_probe',False)
        members={key:self.nodes[key] for key in candidates if belongs(key) and
                 not self._disconnected_on_floor(floor,key) and
                 (probe or not self._floor_records(self.floor_blacklist,floor,key)) and
                 (probe or self._failure_count(floor,key)==failures)}
        if probe and members:
            failures=self.probe_failure_count(members,floor,max_attempts)
        small_limit=self.map.settings.floor_failed_small_cluster_max_cells
        small=bounded_review and failures>0 and small_limit and self._small_floor_members(
            cluster['members'],belongs,small_limit)
        search=self.floor_view_searches.get(cid) if bounded_review or self.floor_query_local else None
        if search is None:search=self.finished_floor_searches.get(cid)
        tested=frozenset(search.tested_poses|search.rejected) if search is not None else frozenset()
        resume=tuple(p for p in (search.direction_poses or ()) if p not in tested) if search is not None else ()
        return FloorAttempt(cid,floor,members,local,fast,failures,max_attempts,bounded_review,
                            bool(small),tested,resume,self.floor_query_local,
                            frozenset(search.rejected) if search is not None else frozenset(),
                            xy_tolerance=getattr(self,'floor_query_tolerance',.15))

    def reject_floor_view(self, cid, pose, timed_out, blockers, elapsed=0.):
        search=self.floor_view_searches.get(cid)
        if search is None:return False
        pose=tuple(pose)
        if pose not in search.rejected:
            search.elapsed+=max(0.,elapsed)
        search.rejected.add(pose)
        if search.first_rejected is None:search.first_rejected=pose
        search.route_timeout|=timed_out
        search.blockers=self.map.merge_unknown_blockers(search.blockers+list(blockers),pose)
        return True

    def reject_floor_route(self, cid, ground, origin):
        """Remember one failed destination, never retire its whole frontier.

        Reuse physical boundary/station history so relabeling and comparison
        resets cannot restart it. Changed local geometry reopens the station.
        """
        model=self.observation_model
        attempts=[a for key,a in model.preview_attempts.items() if key[1]==cid]
        attempt=next((a for a in reversed(attempts) if a.members),None)
        if attempt is None:attempt=self.begin_floor_attempt(cid)
        if attempt is None:return False
        members=self.remaining_floor_members(attempt.members)
        if not members:return True
        s=self.map.settings
        ground=tuple(map(float,ground))
        # Track actual relevant columns, not map versions or hit timestamps.
        columns={key[1:3] for key in members}
        count=max(1,math.ceil(math.dist(origin[:2],ground[:2])/s.resolution))
        radius=math.ceil((s.robot_radius+s.safety_margin+attempt.xy_tolerance)/s.resolution)
        for i in range(count+1):
            p=np.asarray(origin[:2])+(np.asarray(ground[:2])-origin[:2])*(i/count)
            x,y=map(int,self.map.indices(p))
            columns.add((x,y))
        x,y=map(int,self.map.indices(ground))
        columns.update((x+dx,y+dy) for dx in range(-radius,radius+1)
                       for dy in range(-radius,radius+1))
        dependencies={xy:model.ray_evidence(xy) for xy in columns}
        station=(*ground,float(attempt.xy_tolerance))
        for key in members:
            records=self.floor_failed_views.setdefault(key[1:3],{})
            records.setdefault((attempt.floor,self.nodes[key]),{})[station]=dependencies
            self._watch_floor_failure(attempt.floor,key)
        self.reject_floor_view(cid,ground,False,())
        return True

    def floor_observer_evidence(self, search):
        """Local geometry witness; new unrelated frames cannot undo deferral."""
        s=self.map.settings;b=s.block_size
        halo=math.ceil((self.radius+s.robot_radius+s.safety_margin)/s.resolution/b)+1
        tiles={(key[0],key[1]//b,key[2]//b) for key in search.members}
        dependencies={(cut,bx,by) for k,x,y in tiles
            for cut in range(k-1,k+2)
            for bx in range(x-halo,x+halo+1)
            for by in range(y-halo,y+halo+1)}
        versions=self.map.planning_block_versions
        rays={key for result in search.direction_results.values() for key in result[2]}
        return (frozenset(search.members.items()),
                tuple((key,versions.get(key,0)) for key in sorted(dependencies)),
                tuple((key,self.observation_model.ray_evidence(key)) for key in sorted(rays,key=repr)))

    def deferred_floor_observer(self, search, base):
        if not search.deferred_until:return False
        moved=(base is not None and search.deferred_base is not None and
               math.dist(base[:2],search.deferred_base[:2])>=search.tolerance)
        changed=search.deferred_evidence!=self.floor_observer_evidence(search)
        if moved or changed:
            search.deferred_until=0.;search.no_progress_slices=0
            search.progress_signature=None;search.elapsed=0.
            return False
        if time.monotonic()<search.deferred_until:return True
        # One bounded retry after cooldown. Without new internal progress it
        # defers again, rather than regaining a whole unlimited search budget.
        search.deferred_until=0.;search.elapsed=0.
        return False

    def clear_floor_view_search(self, cid):
        self.floor_view_searches.pop(cid,None)
        for key in [key for key,value in self.floor_deferred_searches.items() if value.cluster==cid]:
            self.floor_deferred_searches.pop(key,None)
        self.finished_floor_searches.pop(cid,None)

    def _same_boundary(self, first, second):
        a={source[:2]:source[3] for source in first.sources}
        b={source[:2]:source[3] for source in second.sources}
        common=a.keys() & b.keys()
        return (abs(first.height-second.height)<=self.map.settings.surface_noise_tolerance+1e-7
                and bool(common) and all(a[xy]==b[xy] for xy in common))

    def _floor_records(self, records, floor, key):
        node=self.nodes[key]
        # Task scope controls scheduling, not the identity of an observation.
        # A physical boundary keeps its history across platform/floor handoff.
        return [identity for identity in records.get(key[1:3],())
                if self._same_boundary(node,identity[1])]

    def route_retired(self, floor, key):
        return bool(self._floor_records(self.floor_retired_routes,floor,key))

    def retire_floor_route(self, cid, reason):
        """Retire a physical task, without marking its unknown cells explored."""
        allowed={'pct_partial_goal_known_obstacle','pct_partial_known_barrier',
                 'pct_partial_without_unknown_evidence','pct_partial_unknown_gap_insufficient'}
        if reason not in allowed:return 0
        cluster=self.task_cluster(cid)
        if cluster is None:
            preview=self.observation_model.preview_scopes.get(cid)
            old=preview[2] if preview is not None else None
            members=self.remaining_floor_members(old.members) if old is not None else set()
        else:members=cluster['members']
        floor=self.floor_query[0] if self.floor_query is not None else None
        # IDs and comparison windows can change; boundary evidence is the key.
        owned={key:self.nodes[key] for key in members if key in self.nodes}
        if not owned:return 0
        if all(self.route_retired(floor,key) for key in owned):return len(owned)
        token=self._next_retirement;self._next_retirement+=1
        s=self.map.settings;b=s.block_size
        pad=math.ceil((self.radius+s.robot_radius+s.safety_margin)/s.resolution)
        bounds=(min(k[1] for k in owned)-pad,max(k[1] for k in owned)+pad,
                min(k[2] for k in owned)-pad,max(k[2] for k in owned)+pad)
        tiles={(x,y) for x in range(bounds[0]//b,bounds[1]//b+1)
                       for y in range(bounds[2]//b,bounds[3]//b+1)}
        safe={}
        for tile in tiles:
            for xy in self.map._support_tiles.get(tile,()):
                if not (bounds[0]<=xy[0]<=bounds[1] and bounds[2]<=xy[1]<=bounds[3]):continue
                for h,k in self.map._support_columns.get(xy,()):
                    row=self.map.observed_cell((k,*xy))
                    if row is not None and 0<=self.map.planning_cost((k,*xy))<=20:
                        safe[k,*xy,round(float(h),5)]=(float(row['C']),int(row['c_surface_id']))
        self.floor_route_retirements[token]=dict(members=owned,floor=floor,reason=reason,
                                               bounds=bounds,tiles=tiles,safe=safe)
        for tile in tiles:self.floor_retirement_tiles[tile].add(token)
        for key,boundary in owned.items():
            self.floor_retired_routes.setdefault(key[1:3],{})[floor,boundary]=token
        self.clear_floor_view_search(cid)
        self.floor_query_members.pop(cid,None)
        self.floor_pending=None
        self.query_visited.pop(cid,None)
        self.observation_model.preview_scopes.pop(cid,None)
        for key,attempt in list(self.observation_model.preview_attempts.items()):
            if attempt.cluster==cid or set(attempt.members) & owned.keys():
                self.observation_model.preview_attempts.pop(key,None)
        return len(owned)

    def _reopen_retired_routes(self, changes):
        # Only a newly safe, locally relevant physical support can reopen a
        # retired task. Frame counters, repeated hits and distant changes do not.
        s=self.map.settings;b=s.block_size;reopen=set()
        for k,x,y,_ in changes:
            tokens=self.floor_retirement_tiles.get((x//b,y//b),())
            if not tokens:continue
            row=self.map.observed_cell((k,x,y))
            if (row is None or row['unknown'] or not math.isfinite(row['G']) or
                not self.map.surface_observation.is_ground_source((x,y),int(row['g_surface_id'])) or
                not 0<=self.map.planning_cost((k,x,y))<=20):continue
            ground=float(row['G']);evidence=(k,x,y,round(ground,5))
            for token in tokens:
                record=self.floor_route_retirements[token];lo,hi,bottom,top=record['bounds']
                if not (lo<=x<=hi and bottom<=y<=top):continue
                before=record['safe'].get(evidence)
                if before is not None and not (float(row['C'])>before[0]+s.surface_noise_tolerance or
                                               before[1]==0 and int(row['c_surface_id'])!=0):continue
                if any(abs(ground-boundary.height)<=s.step_max+1e-7 and
                       math.hypot(x-key[1],y-key[2])*s.resolution<=self.radius+s.robot_radius+s.safety_margin
                       for key,boundary in record['members'].items()):reopen.add(token)
        for token in reopen:
            record=self.floor_route_retirements.pop(token)
            for key,boundary in record['members'].items():
                records=self.floor_retired_routes.get(key[1:3],{})
                if records.get((record['floor'],boundary))==token:records.pop((record['floor'],boundary))
                if not records:self.floor_retired_routes.pop(key[1:3],None)
            for tile in record['tiles']:
                self.floor_retirement_tiles[tile].discard(token)
                if not self.floor_retirement_tiles[tile]:del self.floor_retirement_tiles[tile]
            for key in self.remaining_floor_members(record['members']):
                cid=self.task_id(key);self.clear_floor_view_search(cid);self.query_visited.pop(cid,None)
        self.last_work['reopened_route_retirements']=len(reopen)

    def _disconnected_on_floor(self, floor, key):
        if self.route_retired(floor,key):return True
        if any(record[0]==floor for record in self._floor_records(self.floor_known_barriers,floor,key)):
            return True
        height=self.nodes[key].height
        tolerance=self.map.settings.surface_noise_tolerance+1e-7
        return any(band==floor and abs(height-z)<=tolerance
                   for band,z in self.floor_disconnected.get(key[1:3],()))

    def _retire_disconnected(self, floor, members):
        for key in members:
            if self._disconnected_on_floor(floor,key):continue
            xy=key[1:3]
            self.floor_disconnected.setdefault(xy,set()).add((floor,self.nodes[key].height))
            failed=self.floor_failures.get(xy)
            if failed:
                for identity in self._floor_records(self.floor_failures,floor,key):
                    del failed[identity]
                if not failed:del self.floor_failures[xy]

    def remaining_floor_members(self, members):
        return {key for old,boundary in members.items() for key in self.by_column.get(old[1:3],())
                if self._same_boundary(self.nodes[key],boundary)}

    def retry_after_approach(self, cid):
        """A verified new physical stance can retry this task's observations.

        Never changes occupancy, support, completed views or other tasks.
        The caller proves actual motion and safe arrival before using this.
        """
        cluster=self.task_cluster(cid)
        if cluster is None:return 0
        removed=0
        for key in cluster['members']:
            for table in (self.floor_failures,self.floor_local_failures,self.floor_blacklist,
                          self.floor_review_timeouts,self.floor_failed_small,self.floor_known_barriers):
                records=table.get(key[1:3])
                if records is None:continue
                for identity in self._floor_records(table,None,key):
                    if isinstance(records,dict):del records[identity]
                    else:records.discard(identity)
                    removed+=1
                if not records:table.pop(key[1:3],None)
        self.clear_floor_view_search(cid)
        return removed

    def _failure_count(self, scope, key):
        records=self.floor_failures.get(key[1:3],{})
        return max((records[r][0] for r in self._floor_records(self.floor_failures,scope,key)),default=0)

    def probe_failure_count(self, members, floor, limit):
        return max((max(self._failure_count(floor,key),limit if self._floor_records(
            self.floor_blacklist,floor,key) else 0) for key in members),default=0)

    def failed_floor_stations(self, members):
        """Only suppress a pose already failed for every requested member.

        A larger global task can legitimately observe new members from the
        same stance. Independent heights/boundaries never share this history.
        """
        common=None;validated={};evidence={}
        for key in members:
            records=self.floor_failed_views.get(key[1:3],{})
            stations=set()
            for r in self._floor_records(self.floor_failed_views,None,key):
                for station,dependencies in records[r].items():
                    # Reconsider only when this view's physical ray evidence
                    # changes, never for an unrelated map/version update.
                    identity=id(dependencies)
                    if identity not in validated:
                        valid=True
                        for xy,old in dependencies.items():
                            if xy not in evidence:evidence[xy]=self.observation_model.ray_evidence(xy)
                            if evidence[xy]!=old:valid=False;break
                        validated[identity]=valid
                    if not validated[identity]:continue
                    stations.add(station)
            common=stations if common is None else common & stations
            if not common:return ()
        return tuple(sorted(common or ()))

    def failed_floor_stance(self, members, pose, stations=None):
        stations=self.failed_floor_stations(members) if stations is None else stations
        return any(math.dist(pose[:2],p[:2])<=p[3]+1e-7 and
                   abs(pose[2]-p[2])<=self.map.settings.surface_noise_tolerance+1e-7 for p in stations)

    def retry_completion(self, cid, floor, members=None):
        cluster=self.task_cluster(cid)
        if members is None:
            members=cluster['members'] if cluster else ()
        for key in sorted(members):
            if key not in self.nodes:continue
            records=self._floor_records(self.floor_failures,floor,key)
            views=[self.floor_failures[key[1:3]][identity][1] for identity in records]
            for view in views:
                if view is not None:return view
        return None

    def settle_floor_attempt(self, attempt, count_failure, completed_view=None, sufficient_progress=False,
                             failure_reason=None):
        if attempt is None:return 'untracked'
        self.clear_floor_view_search(attempt.cluster)
        if not count_failure and not sufficient_progress:return 'inconclusive'
        # Match physical evidence in the column. Component IDs and cut aliases
        # can change while the robot is travelling to the observation.
        remaining=self.remaining_floor_members(attempt.members)
        if not remaining:return 'progress' if sufficient_progress else 'cluster_changed'
        if count_failure and not sufficient_progress and completed_view is not None:
            poses=[completed_view]+([attempt.planned_pose] if attempt.planned_pose is not None else [])
            dependencies=(self.observation_model.current_view_dependencies
                if failure_reason not in ('frontier_outside_lidar_view','frontier_outside_observation_range') else {})
            for key in remaining:
                records=self.floor_failed_views.setdefault(key[1:3],{})
                stations=records.setdefault((attempt.floor,self.nodes[key]),{})
                for p in poses:stations[(*map(float,p[:3]),float(attempt.xy_tolerance))]=dependencies
        if attempt.local_search and not sufficient_progress and failure_reason!='floor_low_progress':
            cluster=self.task_cluster(attempt.cluster)
            if cluster is not None:
                candidates=cluster['members']
            else:
                # Component IDs may change during travel. Classify today's
                # complete tasks, not just the old window's surviving cells.
                candidates=set()
                for cid in {self.task_id(key) for key in remaining}:
                    current=self.task_cluster(cid)
                    if current is not None:candidates.update(current['members'])
                if not candidates:candidates=remaining
            belongs=lambda key:abs(self.nodes[key].height-attempt.floor[0])<=attempt.floor[1]
            if not self._small_floor_members(candidates,belongs,max(3,self.map.settings.fast_min_visible_cells)-1):
                # A restricted window cannot settle a large floor task. Even
                # all locally tested rays being occluded is only a local
                # conclusion; the global first pass must get its own search.
                for key in remaining:
                    self.floor_local_failures.setdefault(key[1:3],{})[(attempt.floor,self.nodes[key])]=(
                        1,completed_view,failure_reason,attempt.tested_poses,attempt.resume_poses,
                        attempt.rejected_poses)
                    self._watch_floor_failure(attempt.floor,key)
                return 'first_no_progress'
        if count_failure and failure_reason!='floor_known_barrier':
            for key in remaining:self._watch_floor_failure(attempt.floor,key)
        if attempt.bounded_review and attempt.review and failure_reason in (
                'floor_observer_timeout','floor_route_timeout','floor_missing_connection'):
            for key in remaining:
                self.floor_review_timeouts.setdefault(key[1:3],set()).add((attempt.floor,self.nodes[key]))
            return 'review_timed_out'
        if sufficient_progress:
            for key in remaining:
                xy=key[1:3]
                records=self.floor_failures.get(xy,{})
                for identity in self._floor_records(self.floor_failures,attempt.floor,key):
                    del records[identity]
                if not records:self.floor_failures.pop(xy,None)
                for table in (self.floor_blacklist,self.floor_review_timeouts,self.floor_failed_small,self.floor_failed_views):
                    rows=table.get(xy)
                    if rows is None:continue
                    for identity in self._floor_records(table,attempt.floor,key):
                        if isinstance(rows,dict):del rows[identity]
                        else:rows.discard(identity)
                    if not rows:table.pop(xy,None)
            return 'progress'
        failures=attempt.failures+1
        exhausted=(failures>=attempt.max_attempts or failure_reason=='floor_known_barrier' or
                   (failure_reason=='floor_no_observation' and not attempt.local_search))
        for key in remaining:
            xy=key[1:3]
            record=(attempt.floor,self.nodes[key])
            if failure_reason=='floor_known_barrier':
                self.floor_known_barriers.setdefault(xy,set()).add(record)
                continue
            if exhausted:
                self.floor_blacklist.setdefault(xy,set()).add(record)
                if attempt.failed_small:self.floor_failed_small.setdefault(xy,set()).add(record)
            # Exhaustion must retain its count; a near-review is allowed to
            # search for a new view, not to turn failure #2 back into #1.
            self.floor_failures.setdefault(xy,{})[record]=(max(failures,self._failure_count(attempt.floor,key)),
                completed_view,failure_reason,attempt.tested_poses,attempt.resume_poses,attempt.rejected_poses)
        if not exhausted:
            return 'first_no_progress' if failures==1 else 'deferred'
        if failure_reason=='floor_disconnected':
            self._retire_disconnected(attempt.floor,remaining)
        return 'blacklisted'

    def physical_targets(self, members):
        """Return one XYZ per physical boundary, with all cut aliases."""
        groups={}
        s=self.map.settings
        for key in sorted(members,key=lambda k:(k[1:3],self.nodes[k].height,k)):
            node=self.nodes[key]
            column=groups.setdefault(key[1:3],[])
            for _,aliases in column:
                if all(self._same_boundary(node,self.nodes[alias]) for alias in aliases):
                    aliases.append(key)
                    break
            else:column.append((key,[key]))
        return [((s.origin_x+x*s.resolution,s.origin_y+y*s.resolution,self.nodes[rep].height),aliases)
                for (x,y),column in groups.items() for rep,aliases in column]

    def _small_floor_members(self, members, belongs, limit):
        """Classify the complete floor cluster, stopping once it is large enough."""
        floor_members, columns = set(), set()
        for key in members:
            if belongs(key):
                floor_members.add(key)
                columns.add(key[1:3])
                if len(columns)>limit:
                    return set()
        return floor_members if len(self.physical_targets(floor_members))<=limit else set()

    def floor_observation_counts(self, covered):
        # One XY can have duplicate cuts and independent physical surfaces.
        columns={}
        for (xy,boundary),matches in sorted(covered.items(),key=lambda item:item[0][1].height):
            groups=columns.setdefault(xy,[])
            for group in reversed(groups):
                if all(self._same_boundary(boundary,other) for other in group['boundaries']):
                    group['boundaries'].append(boundary)
                    group['matches'].update(matches)
                    break
            else:
                groups.append(dict(height=boundary.height,boundaries=[boundary],matches=set(matches)))
        resolved=sum(all(self.map.frontier_observed(b.layer,xy)
                         for b in group['boundaries'])
                     for xy,groups in columns.items() for group in groups)
        return sum(map(len,columns.values())),resolved

    def physical_tasks(self):
        """Committed task/spatial indexes; queries never rebuild their contents."""
        return self._physical_task_cache

    def _update_physical_tasks(self, changed_clusters, columns):
        began=time.monotonic()
        tasks,spatial,owners,aliases=self._physical_task_cache
        forward=tuple((dx,dy) for dx,dy in DIRECTIONS if (dx,dy)>(0,0))
        tolerance=self.map.settings.surface_noise_tolerance+1e-7
        columns=set(columns)
        columns.update((x-dx,y-dy) for x,y in tuple(columns) for dx,dy in forward
                       if (x-dx,y-dy) in self.by_column or (x-dx,y-dy) in self._physical_column_edges)
        touched=set(changed_clusters)
        for xy in columns:
            for first,last in self._physical_column_edges.get(xy,()):
                touched.update((first,last))
            touched.update(self.membership[key] for key in self.by_column.get(xy,()))

        for xy in columns:
            previous=self._physical_column_edges.pop(xy,set())
            current=set()
            for _,members in self.physical_targets(self.by_column.get(xy,())):
                ids=sorted({self.membership[key] for key in members})
                current.update((ids[0],other) for other in ids[1:])
            # Same-ground sparse cuts can express one continuous observed
            # edge even when intermediate cuts have no frontier members.
            # Index each cross-cut contact at just one end of the XY pair.
            x,y=xy
            for dx,dy in forward:
                other_xy=x+dx,y+dy
                for key in self.by_column.get(xy,()):
                    first=self.nodes[key]
                    a={p[:2]:p[3] for p in first.sources}
                    for other in self.by_column.get(other_xy,()):
                        if key[0]==other[0]:continue
                        last=self.nodes[other]
                        if abs(first.height-last.height)>tolerance:continue
                        b={p[:2]:p[3] for p in last.sources}
                        if any(a[p]!=b[p] for p in a.keys() & b.keys()):continue
                        if any(max(abs(ax-bx),abs(ay-by))<=1 and
                               abs(ah-bh)<=tolerance
                               for ax,ay,ah,_ in first.sources for bx,by,bh,_ in last.sources):
                            current.add(tuple(sorted((self.membership[key],self.membership[other]))))
            for first,last in previous-current:
                for source,target in ((first,last),(last,first)):
                    neighbours=self._physical_contacts[source]
                    neighbours[target]-=1
                    if not neighbours[target]:
                        del neighbours[target]
                    if not neighbours:
                        del self._physical_contacts[source]
            for first,last in current-previous:
                self._physical_contacts.setdefault(first,Counter())[last]+=1
                self._physical_contacts.setdefault(last,Counter())[first]+=1
            if current:
                self._physical_column_edges[xy]=current

        # Include whole old tasks when a changed column joins or separates
        # their aliases. Everything else retains its cached task and views.
        affected=set(touched)
        pending=deque(touched)
        visited_tasks=set()
        while pending:
            cid=pending.popleft()
            neighbours=set(self._physical_contacts.get(cid,()))
            task_id=owners.get(cid)
            if task_id is not None and task_id not in visited_tasks:
                visited_tasks.add(task_id)
                neighbours.update(aliases[task_id])
            new=neighbours-affected
            affected.update(new)
            pending.extend(new)
        for task_id in visited_tasks:
            task=tasks.pop(task_id)
            for tile in task['tiles']:
                spatial[tile].remove(task_id)
                if not spatial[tile]:
                    del spatial[tile]
            for cid in aliases.pop(task_id):
                del owners[cid]
                self.duplicate_groups.pop(cid,None)

        remaining={cid for cid in affected if cid in self.clusters}
        while remaining:
            first=min(remaining)
            remaining.remove(first)
            group={first}
            pending=deque([first])
            while pending:
                for other in self._physical_contacts.get(pending.popleft(),{}).keys() & remaining:
                    remaining.remove(other)
                    group.add(other)
                    pending.append(other)
            # Cross-cut contacts only identify alternative representations.
            # Preserve every slice cluster's identity and original members.
            duplicate_group=frozenset(group)
            for cid in group:
                task=self.clusters[cid]
                tasks[cid]=task;aliases[cid]={cid};owners[cid]=cid
                self.duplicate_groups[cid]=duplicate_group
                for tile in task['tiles']:
                    spatial.setdefault(tile,set()).add(cid)
        self.last_work['physical_columns_checked']=len(columns)
        self.last_work['physical_clusters_updated']=len(affected)
        self.last_work['physical_tasks_ms']=1000*(time.monotonic()-began)

    def _cluster_fragments(self, cid):
        owner=self.components.by_namespace[cid % SLICE_ID_STRIDE]
        return owner.cluster_fragments[cid]

    def describe_task(self, cid, members):
        s=self.map.settings
        points=np.asarray([point for point,_ in self.physical_targets(members)])
        at=int(np.argmin(np.linalg.norm(points-np.median(points,axis=0),axis=1)))
        point=points[at]
        return dict(id=cid,members=members,tiles={(k[1]//s.block_size,k[2]//s.block_size) for k in members},
                    revision=self.revision,frontier=point.tolist(),cell=self.map.indices(point).tolist(),
                    gain=len(points)*s.resolution,cells=len(points),
                    display=points[np.linspace(0,len(points)-1,min(len(points),256),dtype=int)].tolist())

    def query(self, base=None, minimum_distance=0., window_size=None, query_budget=0., continuation=None,
              floor=None, stairs=(), evaluate_observers=True, fast=False, prune_disconnected=False,
              floor_selection=None, attempt_scope=None, max_attempts=2, ascent_limits=None,
              ordinary_floor=True, review_remaining=None, selection_layer=None, excluded_clusters=(),nearby_review=False,
              platform_evidence=None, floor_identity=None,exclude_platform=None):
        began=time.monotonic()
        if getattr(self.map,'radar_frontier_layer',None) is not None:
            selection_layer=self.map.radar_frontier_layer
        s=self.map.settings
        output=[]
        managed_cross=attempt_scope is not None
        seek_ascent=managed_cross and continuation is None
        bounded_floor=evaluate_observers and (managed_cross or (floor is not None and continuation is None))
        ordinary_floor=ordinary_floor and bounded_floor and not managed_cross
        if floor is not None and continuation is None and not managed_cross:
            selection_layer=None
        local_first=ordinary_floor and window_size is not None
        if nearby_review and (not local_first or floor_selection is None or query_budget<=0.):
            raise ValueError('nearby_review_requires_bounded_floor_query')
        self.finished_floor_searches.clear()
        review_enabled=nearby_review or not ordinary_floor or s.floor_global_review_enabled
        small_limit=s.floor_failed_small_cluster_max_cells if ordinary_floor else 0
        bounded_review=ordinary_floor and review_enabled and review_remaining is not None
        connectivity_deadline=began+.08
        task_scope=attempt_scope if managed_cross else (floor_identity if floor_identity is not None else floor)
        floor_selection=floor_selection if bounded_floor else None
        prune_disconnected=prune_disconnected and bounded_floor and not managed_cross and base is not None
        connectivity=(platform_evidence if platform_evidence is not None else
                      self.map.floor_connectivity(floor) if prune_disconnected else self.map.connectivity)
        component=connectivity.component(self.map.indices(base)) if evaluate_observers and base is not None else None
        unreachable=0
        window=None
        clusters, spatial, _, aliases = self.physical_tasks()
        # A route comparison excludes physical tasks before ranking or
        # resuming observer searches. This is temporary, not failure history.
        excluded=set(excluded_clusters)
        excluded.update(other for cid in tuple(excluded)
                        for other in self.duplicate_groups.get(cid,()))
        ids=clusters.keys()
        if window_size is not None:
            if base is None:raise ValueError('pct_local_window_requires_base')
            radius,above,below=map(float,window_size)
            if not np.isfinite([radius,above,below]).all() or min(radius,above,below)<=0:
                raise ValueError('pct_invalid_local_window')
            base=np.asarray(base,dtype=float)
            window=(base-[radius,radius,below],base+[radius,radius,above])
            s=self.map.settings;b=s.block_size
            lo=np.floor((window[0][:2]-[s.origin_x,s.origin_y])/(s.resolution*b)).astype(int)
            hi=np.floor((window[1][:2]-[s.origin_x,s.origin_y])/(s.resolution*b)).astype(int)
            ids=set()
            for bx in range(lo[0],hi[0]+1):
                for by in range(lo[1],hi[1]+1):ids.update(spatial.get((bx,by),()))
        built_before=self.observer_cache.built
        prepared=[]
        physical_entries={}
        queues=[[] for _ in range(max_attempts)]
        deferred_clusters=set()
        deferred_members=set()
        low_yield_members=set()
        low_yield_clusters=set()
        local_only_clusters=set()
        small_clusters=0
        small_members=set()
        disconnected_members=set()
        review_deferred=set()
        missing_connection=set()
        connection_reviews=set()
        def on_floor(z):
            return abs(z-floor[0]) <= floor[1]

        # Index only the boundary members supported by this floor. The same
        # cluster or XY column can also contain an independent upper boundary.
        floor_members=None
        if floor is not None:
            def belongs(key):
                node=self.nodes[key]
                return on_floor(node.height) and any(on_floor(src[2]) and
                    (platform_evidence is None or platform_evidence.contains_source(src)) for src in node.sources)
            floor_members=belongs
        if seek_ascent:
            max_step,min_rise=ascent_limits

            def ascending_member(key):
                node=self.nodes[key]
                band=attempt_scope[1] if attempt_scope is not None else None
                low=(band[0]+band[1]+1e-7 if band is not None else base[2]+min_rise)
                high=math.inf
                return (low-s.surface_noise_tolerance<=node.height<=high and
                        any(low<=source[2]<=high and
                            (exclude_platform is None or not exclude_platform.contains_source(source))
                            for source in node.sources))

            floor_members=ascending_member
        elif managed_cross:
            level_filter=floor_members
            _,min_height,_=continuation
            def cross_member(key):
                node=self.nodes[key]
                if level_filter is not None:return level_filter(key)
                return node.height>=min_height-s.surface_noise_tolerance and any(
                    source[2]>=min_height for source in node.sources)
            floor_members=cross_member
        for cid in sorted(ids):
            if cid in excluded:continue
            cluster=clusters[cid]
            members=cluster['members']
            if selection_layer is not None:
                members={key for key in members if key[0]==selection_layer}
                if not members:continue
            if window is not None:
                s=self.map.settings
                # A large component may cross the window. Read its local
                # fragments, not every distant member of that component.
                fragments=(fid for alias in aliases[cid]
                           for fid in self._cluster_fragments(alias))
                local_fragments=[fid for fid in fragments if
                    (lo<=self.components.tile(next(iter(self.components.fragments[fid])))[1:]).all() and
                    (hi>=self.components.tile(next(iter(self.components.fragments[fid])))[1:]).all()]
                members={key for fid in local_fragments for key in self.components.fragments[fid] if
                    (selection_layer is None or key[0]==selection_layer) and
                    window[0][0]-1e-8<=s.origin_x+key[1]*s.resolution<=window[1][0]+1e-8 and
                    window[0][1]-1e-8<=s.origin_y+key[2]*s.resolution<=window[1][1]+1e-8 and
                    window[0][2]-1e-8<=self.nodes[key].height<=window[1][2]+1e-8}
            if floor_members is not None:
                members={key for key in members if floor_members(key)}
            members={key for key in members if not self.route_retired(task_scope,key)}
            if not members:continue
            local_only=(local_first and not self._small_floor_members(
                cluster['members'],floor_members,max(3,s.fast_min_visible_cells)-1))
            if local_only:local_only_clusters.add(cid)
            if bounded_floor:
                if local_first and not nearby_review:
                    local_failed={key for key in members if
                        self._floor_records(self.floor_local_failures,task_scope,key)}
                    if local_failed:
                        deferred_members.update(local_failed);deferred_clusters.add(cid)
                        members=members-local_failed
                if prune_disconnected or nearby_review:
                    retired={key for key in members if self._disconnected_on_floor(task_scope,key)}
                    disconnected_members.update(retired)
                    members=members-retired
                blocked=set() if nearby_review else {key for key in members if self._floor_records(self.floor_blacklist,task_scope,key)}
                if blocked:
                    deferred_members.update(blocked)
                    deferred_clusters.add(cid)
                    members=members-blocked
                    if bounded_review:
                        failed_small={key for key in blocked if self._floor_records(self.floor_failed_small,task_scope,key)}
                        if failed_small:
                            small_clusters+=1
                            small_members.update(failed_small)
                            deferred_members.difference_update(failed_small)
                tasks={}
                for key in members:
                    failures=self._failure_count(task_scope,key)
                    # A bounded probe can revisit scheduling deferrals, but leaves
                    # history and all physical safety/known-barrier checks intact.
                    if nearby_review:failures=0
                    if failures<max_attempts:
                        tasks.setdefault(failures,set()).add(key)
                failed_members={key for failures,keys in tasks.items() if failures for key in keys}
                if failed_members:
                    if bounded_review:
                        timed_out={key for key in failed_members if
                                   self._floor_records(self.floor_review_timeouts,task_scope,key)}
                        needs_connection=any(self.floor_failures[key[1:3]][record][2]=='floor_missing_connection'
                                             for key in failed_members
                                             for record in self._floor_records(self.floor_failures,task_scope,key))
                        if needs_connection:connection_reviews.add(cid)
                        waiting=needs_connection and (component is None or time.monotonic()>=connectivity_deadline or
                                 self.observer_cache.disconnected(failed_members,connectivity,component,floor))
                        if waiting:
                            missing_connection.add(cid)
                        if timed_out or (review_remaining<=0. and not waiting):
                            review_deferred.add(cid)
                        if waiting:
                            timed_out=failed_members
                        if timed_out or review_remaining<=0.:
                            deferred_members.update(timed_out if review_remaining>0. else failed_members)
                            for count in tasks:
                                if count:
                                    tasks[count]-=timed_out
                            if review_remaining<=0.:
                                tasks={0:tasks[0]} if 0 in tasks else {}
                    small=not bounded_review and small_limit and self._small_floor_members(cluster['members'],floor_members,small_limit)
                    if small:
                        small_clusters+=1
                        small_members.update(failed_members)
                    elif not review_enabled:
                        deferred_members.update(failed_members)
                        deferred_clusters.add(cid)
                    if small or not review_enabled:
                        tasks={0:tasks[0]} if 0 in tasks else {}
            else:
                tasks={0:members}
            for failures,task in tasks.items():
                if not task:continue
                physical=self.physical_targets(task)
                if base is None:
                    rank=-len(physical)
                else:
                    xyz=np.asarray([point for point,_ in physical])
                    rank=float(np.linalg.norm(xyz-base,axis=1).min())-math.log1p(len(xyz)*s.resolution)
                    if bounded_floor and not managed_cross:
                        from .pct_frontier_observers import observation_effort
                        rank=observation_effort(float(np.linalg.norm(xyz[:,:2]-base[:2],axis=1).min()),len(xyz))
                priority=int(failures>0 and cid in connection_reviews)
                if managed_cross:
                    if seek_ascent:
                        priority=max(0.,min(self.nodes[k].height for k in task)-base[2])
                    else:
                        priority=int(not any(self.nodes[k].height>base[2]+.005 for k in task))
                queues[failures].append(((priority,rank),cid,task))
                physical_entries[cid,failures]=physical
        reviews={min(self.duplicate_groups.get(cid,frozenset((cid,))))
                 for queue in queues[1:] for _,cid,_ in queue}
        allowed_rounds=len(queues) if window is None or managed_cross else 1
        failures=next((i for i in range(allowed_rounds) if queues[i]),0)
        prepared=queues[failures]
        # Offer one best slice representation per repeated boundary. A failed
        # first choice leaves the other cuts intact for the bounded review.
        def representation_rank(row):
            rank,cid,members=row
            tried=failures>0 and any(record[1].layer==key[0] for key in members
                for record in self._floor_records(self.floor_failures,task_scope,key))
            return tried,rank,cid
        chosen=[];represented=set()
        for row in sorted(prepared,key=representation_rank):
            group=self.duplicate_groups.get(row[1],frozenset((row[1],)))
            if group & represented:continue
            represented.update(group);chosen.append(row)
        prepared=chosen
        reviewing=failures>0 or nearby_review
        expanded_members=set()
        expanded_clusters=set()
        if ordinary_floor and window is None and not reviewing:
            for _,cid,members in prepared:
                expanded={key for key in members if
                    self._floor_records(self.floor_local_failures,task_scope,key)}
                if expanded:
                    expanded_members.update(expanded);expanded_clusters.add(cid)
        band_search=ordinary_floor and floor_selection is not None and s.floor_observation_band_search
        directional=ordinary_floor and floor_selection is not None and (band_search or (
            bounded_review if reviewing else s.floor_four_direction_search))
        entries={}
        # Match suspended searches to current physical members, including
        # components rekeyed by incremental map updates.
        resume=None
        resumed_ms=0.
        resumed_slices=0
        if bounded_floor and self.floor_pending is not None:
            old_floor,old_failures,old_members,resumed_ms,resumed_slices=self.floor_pending
            if (old_floor==task_scope and old_failures==failures and self.floor_query_local==local_first and
                    getattr(self,'floor_query_probe',False)==nearby_review):
                remaining=self.remaining_floor_members(old_members)
                resume=next((cid for _,cid,members in prepared if remaining & members),None)
            self.floor_pending=None
        search_scope=(task_scope,window_size is None,failures, floor is not None,selection_layer,nearby_review)
        rotate_local=floor_selection is not None and window is not None and not managed_cross and not reviewing
        if floor_selection is not None:
            active_searches={}
            pool={id(search):search for search in
                  (*self.floor_view_searches.values(),*self.floor_deferred_searches.values())}
            for search in sorted(pool.values(),key=lambda s:-s.last_slice):
                if search.scope!=search_scope:continue
                remaining=self.remaining_floor_members(search.members)
                if not remaining:continue
                overlap,cid=max(((len(remaining & members),cid) for _,cid,members in prepared),default=(0,None))
                if overlap and cid not in active_searches:
                    search.cluster=cid
                    active_searches[cid]=search
            held={cid:search for cid,search in self.floor_view_searches.items() if cid in excluded}
            self.floor_view_searches=held | active_searches
            route_retries=[cid for cid,search in active_searches.items()
                           if search.direction_center is not None and search.rejected]
            if route_retries:
                resume=max(route_retries,key=lambda cid:active_searches[cid].last_slice)
            elif not rotate_local and active_searches:
                resume=max(active_searches,key=lambda cid:active_searches[cid].last_slice)
        self.floor_query=(task_scope,floor_members,fast,failures,max_attempts,bounded_review) if bounded_floor else None
        self.floor_query_tolerance=floor_selection[2] if floor_selection is not None else .15
        self.floor_query_local=local_first
        self.floor_query_probe=nearby_review
        self.floor_query_members={cid:members for _,cid,members in prepared} if bounded_floor else {}
        scoped_cells=0
        for _,cid,members in prepared:
            cluster=clusters[cid];gain=0.
            if window is not None or bounded_floor or floor is not None:
                xyz=np.asarray([point for point,_ in physical_entries[cid,failures]])
                scoped_cells+=len(xyz)
                at=0 if base is None else int(np.argmin(np.linalg.norm(xyz-base,axis=1)))
                frontier=xyz[at].tolist()
                output.append(dict(id=cid,revision=cluster['revision'],frontier=frontier,
                    cell=self.map.indices(frontier).astype(int).tolist(),gain=gain,cells=len(xyz),
                    display=xyz[np.linspace(0,len(xyz)-1,min(len(xyz),256),dtype=int)].tolist(),observations=[]))
            else:
                scoped_cells+=cluster['cells']
                output.append({name:cluster[name] for name in ('id','revision','frontier','cell','gain','cells','display')}|
                              dict(observations=[],gain=gain))
            output[-1]['attempt']=(self.probe_failure_count(members,task_scope,max_attempts)+1
                if nearby_review else failures+1) if bounded_floor else 0
            output[-1]['observation_yaws']=[]
            output[-1]['observers_evaluated']=False
            output[-1]['observers_complete']=False
            entries[cid]=output[-1]
            if ordinary_floor and base is not None:
                nearest=float(np.linalg.norm(xyz[:,:2]-np.asarray(base)[:2],axis=1).min())
                # Every generated station lies within radius of a boundary
                # member. Triangle inequality gives a lower bound even while
                # parking/visibility search has not produced a station yet.
                entries[cid]['observer_distance_lower_bound']=max(0.,nearest-self.radius)
        scope=(None if base is None else tuple(np.rint(np.asarray(base)/self.map.settings.resolution).astype(int)),
               None if window_size is None else tuple(window_size),minimum_distance,continuation,task_scope,
               reviewing,fast,selection_layer,nearby_review)
        if evaluate_observers and (self.query_scope!=scope or not query_budget):
            self.query_visited.clear();self.query_scope=scope
        slice_budget=floor_selection[-1] if floor_selection is not None and reviewing else query_budget
        if bounded_review and reviewing:
            slice_budget=min(.20,slice_budget) if slice_budget else .20
        preparation_ms=1000*(time.monotonic()-began)
        deadline=(time.monotonic() if bounded_floor else began)+slice_budget if slice_budget else None
        if bounded_review and reviewing:
            deadline=min(deadline if deadline is not None else math.inf,began+review_remaining)
        no_view_clusters=[]
        timed_out_clusters=[]
        deferred_observer_clusters=[]
        deferred_skipped=0
        observer_progress=[]
        skipped=set()
        checked=0;geometry_ms=visibility_ms=0.;phase_ms={}
        # Do not spend the bounded route-comparison budget on large distant
        # clusters before offering nearby physical tasks. Size is the second
        # priority after the controller verifies a short direct connection.
        def nearby_distance(row):
            if not ordinary_floor or base is None:return 0.
            xyz=np.asarray([point for point,_ in physical_entries[row[1],failures]])
            return float(np.linalg.norm(xyz[:,:2]-base[:2],axis=1).min())
        ordered=sorted(prepared,key=lambda row:(row[1]!=resume,nearby_distance(row),
            -entries[row[1]]['cells'] if ordinary_floor else 0,row[0],row[1]))
        engine=self.observation_model.pose_search
        # Reuse bounded numeric prefilters only within the same map generation.
        # Public safety caches retain their exact dependency checks.
        if engine._observer_stamp!=engine._observer_generation():engine._observer_fields={}
        engine.observer_batch_stats={}
        if rotate_local and not ordinary_floor:
            def last_slice(row):
                search=self.floor_view_searches.get(row[1])
                return search.last_slice if search is not None else 0

            ordered[:4]=sorted(ordered[:4],key=lambda row:(row[1]!=resume,last_slice(row)))
        for _,cid,members in (ordered if evaluate_observers else ()):
            revision=clusters[cid]['revision']
            prior=self.query_visited.get(cid)
            if not bounded_floor and query_budget and prior is not None and prior[:2]==(revision,members):
                continue
            self.query_visited.pop(cid,None)
            if deadline is not None and (checked or (bounded_review and reviewing)) and (
                    checked>=4 or time.monotonic()>=deadline):break
            cluster=clusters[cid]
            observer_started=time.monotonic() if directional else None
            if prune_disconnected and component is not None:
                start_geometry=time.monotonic()
                disconnected=self.observer_cache.disconnected
                if disconnected(members,connectivity,component,floor):
                    # The local window and the review queue may only hold a
                    # subset. Count a failure only with a full-task proof;
                    # the controller settles it through the same two attempts
                    # used for observation and execution failures.
                    whole={key for key in cluster['members'] if floor_members(key) and
                           not self._disconnected_on_floor(floor,key) and
                           (nearby_review or not self._floor_records(self.floor_blacklist,floor,key)) and
                           (nearby_review or self._failure_count(task_scope,key)==failures)}
                    proven=whole==members or disconnected(whole,connectivity,component,floor)
                    if proven:
                        reason='floor_disconnected'
                        if bounded_review and time.monotonic()<connectivity_deadline:
                            reason='floor_known_barrier' if connectivity.known_barrier(
                                self.map.indices(base),self.observer_cache.station_cells(whole,floor),
                                min(time.monotonic()+.04,connectivity_deadline)) else 'floor_missing_connection'
                        elif bounded_review:
                            reason='floor_missing_connection'
                        entries[cid].update(floor_failure=reason,
                            observers_evaluated=True,observers_complete=True)
                        no_view_clusters.append(cid)
                    elif window is not None:
                        # Other members outside this window may have a route.
                        # Let the global pass examine them without charging an attempt.
                        scoped_cells-=entries[cid]['cells']
                        skipped.add(cid)
                        self.floor_query_members.pop(cid,None)
                    if proven or window is not None:
                        self.clear_floor_view_search(cid)
                        self.observer_cache.discard_search(members)
                        checked+=1
                        geometry_ms+=1000*(time.monotonic()-start_geometry)
                        continue
                geometry_ms+=1000*(time.monotonic()-start_geometry)
            completed=self._completed_near(members)
            retry=self.retry_completion(cid,task_scope,members) if reviewing else None
            # A failed view search has no coverage record, but its old stand
            # position can still be avoided when choosing the review pose.
            if retry is not None and len(retry)==3 and retry not in completed and not (bounded_review and reviewing):
                completed.append(retry)
            observer_args=(members,base,minimum_distance,completed,component,window,deadline)
            observer_options={}
            prior_rejected=set()
            if ordinary_floor and window is None:
                for key in members:
                    for record in self._floor_records(self.floor_local_failures,task_scope,key):
                        history=self.floor_local_failures[key[1:3]][record]
                        # Route rejection belongs to the stance itself. A
                        # failed local view may still see other members of
                        # the full cluster, so do not discard every tried ray.
                        if len(history)>5:prior_rejected.update(history[5])
                if prior_rejected:observer_options['rejected']=prior_rejected
            if continuation is not None:observer_options['continuation']=continuation
            if ascent_limits is not None:observer_options['ascent_limits']=ascent_limits
            if floor is not None:observer_options['floor']=floor
            observer_options['physical']=physical_entries[cid,failures]
            if prune_disconnected or platform_evidence is not None:
                observer_options['connectivity']=connectivity
            if fast:observer_options['minimum_gain']=1
            if observer_started is None:
                observer_started=time.monotonic()
            if floor_selection is not None:
                search=self.floor_view_searches.get(cid)
                if search is None:
                    search=self.floor_view_searches[cid]=FloorViewSearch(cid,search_scope,{})
                search.cluster=cid
                search.members={key:self.nodes[key] for key in members}
                search.band_search=band_search
                search.tolerance=floor_selection[2]
                if self.deferred_floor_observer(search,base):
                    entries[cid].update(observers_complete=False,observer_deferred=True,
                                        observer_pending_reason='observer_no_progress_cooldown')
                    deferred_observer_clusters.append(cid)
                    deferred_skipped+=1
                    observer_progress.append(dict(cluster=cid,reason='observer_no_progress_cooldown',
                        work_units=sum(search.progress()),
                        tested=len(search.tested_poses),resolved=len(search.direction_results),
                        no_progress_slices=search.no_progress_slices,
                        retry_after=max(0.,search.deferred_until-time.monotonic())))
                    continue
                self.floor_view_slice+=1
                search.last_slice=self.floor_view_slice
                admission,arrival_geometry,tolerance,first_budget,review_budget,_=floor_selection
                search.tolerance=tolerance
                total_budget=review_budget if reviewing else first_budget
                if directional:
                    total_budget=min(1.,review_budget) if reviewing else s.floor_direction_search_timeout
                    if search.direction_center is None:
                        search.direction_center=tuple(cluster['frontier'][:2])
                        if reviewing:
                            records=[table[key[1:3]][record] for table in (
                                     (self.floor_failures,self.floor_local_failures) if nearby_review else (self.floor_failures,))
                                     for key in members for record in self._floor_records(table,task_scope,key)]
                            search.rejected.update(p for record in records for p in record[3])
                            search.resume_poses=tuple(dict.fromkeys(p for record in records for p in record[4]))
                            if not band_search:search.pose_limit=2
                remaining=max(0.,total_budget-search.elapsed)
                limit=observer_started+remaining
                if directional:
                    observer_options.update(direction_search=search,direction_deadline=limit)
                if deadline is not None:limit=min(deadline,limit)
                observer_args=observer_args[:6]+(limit,)
                observer_options.update(admission=(admission,arrival_geometry,tolerance,remaining>0.),
                                        rejected=search.rejected | prior_rejected | search.compared_poses)
            if floor_selection is not None and remaining<=0.:
                # A direction deadline in the past would otherwise report
                # pending forever before reaching the no-new-work check.
                # Exhaust only this bounded station search, not the cluster.
                observations=[]
                self.observer_cache.pending=False
                self.observer_cache.geometry_ms=self.observer_cache.visibility_ms=0.
                self.observer_cache.phase_ms={};self.observer_cache.last_views={}
                self.observer_cache.last_unreachable=0;self.observer_cache.unknown_blockers=[]
            else:observations=self._observers(*observer_args,**observer_options)
            # Prefer a new view. Allow one more look if the first failed
            # sweep's visit mask removes the last available option.
            if (not observations and not self.observer_cache.pending and retry in completed and
                    not (bounded_review and reviewing) and (floor_selection is None or remaining>0.)):
                retry_args=observer_args[:3]+([p for p in completed if p!=retry],)+observer_args[4:]
                observations=self._observers(*retry_args,**observer_options)
            checked+=1
            geometry_ms+=self.observer_cache.geometry_ms
            visibility_ms+=self.observer_cache.visibility_ms
            for phase,elapsed in self.observer_cache.phase_ms.items():
                phase_ms[phase]=phase_ms.get(phase,0.)+elapsed
            complete=not self.observer_cache.pending
            unreachable+=self.observer_cache.last_unreachable
            failed_stations=self.failed_floor_stations(members)
            observations=[p for p in observations if not self.failed_floor_stance(members,p,failed_stations)]
            views=[self.observer_cache.last_views[tuple(p)] for p in observations]
            # A cluster's geometric representative may be hidden even when
            # another part is visible. Dispatch an actually visible member,
            # and retain only poses that can observe that same target.
            if views and 'target' in views[0]:
                target=views[0]['target']
                admitted=[(p,v) for p,v in zip(observations,views)
                          if np.any(np.all(np.abs(v['visible_targets']-target)<=1e-7,axis=1))]
                observations=[p for p,_ in admitted];views=[v for _,v in admitted]
                if views:
                    entries[cid].update(frontier=list(target),cell=self.map.indices(target).astype(int).tolist())
            gain=max((v['gain'] for v in views),default=0)*self.map.settings.resolution
            entries[cid].update(observations=observations,gain=gain,observers_evaluated=True,
                                observers_complete=complete,observation_yaws=[v['yaw'] for v in views],
                                observation_gains=[v['gain'] for v in views])
            if directional:
                entries[cid]['direction_limited']=True
            if band_search and observations and all(tuple(p) in search.band_scores for p in observations):
                entries[cid]['band_search']=True
                entries[cid]['observation_band_scores']=[list(search.band_scores[tuple(p)]) for p in observations]
                entries[cid]['observation_bands']=search.band_diagnostics
            if bounded_floor:
                elapsed_ms=1000*(time.monotonic()-observer_started)+(resumed_ms if cid==resume else 0.)
                if floor_selection is not None:
                    search.elapsed+=time.monotonic()-observer_started
                    entries[cid]['observer_ms']=1000*search.elapsed
                    search.blockers=self.map.merge_unknown_blockers(
                        search.blockers+self.observer_cache.unknown_blockers,base)
                    if observations:
                        break
                    if complete and search.compared_poses:
                        # Feasible retained routes were omitted only for this
                        # comparison. Exhausting the remaining stations is not
                        # an observation or route failure for the physical task.
                        entries[cid]['comparison_exhausted']=True
                        continue
                    if band_search and not complete:
                        # A scheduling slice is not evidence that the entire
                        # cluster is blocked. Keep tested poses/caches and let
                        # the next callback continue with a fresh work window.
                        entries[cid]['observer_pending_reason']='observation_band_budget'
                        now=time.monotonic();progress=search.progress()
                        if progress!=search.progress_signature:
                            search.progress_signature=progress;search.progress_at=now;search.no_progress_slices=0
                        else:search.no_progress_slices+=1
                        observer_progress.append(dict(cluster=cid,reason='observation_band_budget',
                            work_units=sum(progress),
                            tested=len(search.tested_poses),resolved=len(search.direction_results),
                            no_progress_slices=search.no_progress_slices,
                            no_progress_seconds=max(0.,now-search.progress_at)))
                        if (search.no_progress_slices>=s.floor_observer_no_progress_slices and
                                now-search.progress_at>=s.floor_observer_no_progress_seconds):
                            search.deferred_until=now+s.floor_observer_retry_seconds
                            search.deferred_evidence=self.floor_observer_evidence(search)
                            search.deferred_base=None if base is None else tuple(base)
                            entries[cid].update(observer_deferred=True,
                                observer_pending_reason='observer_no_progress_deferred')
                            observer_progress[-1]['reason']='observer_no_progress_deferred'
                            deferred_observer_clusters.append(cid)
                            self.floor_deferred_searches[search.scope,cid]=search
                            while len(self.floor_deferred_searches)>64:
                                self.floor_deferred_searches.pop(next(iter(self.floor_deferred_searches)))
                            continue
                        if search.elapsed>=total_budget:search.elapsed=0.
                        break
                    if not complete and search.elapsed<total_budget:
                        if rotate_local:continue
                        break
                    entries[cid]['floor_failure']=(
                        'floor_route_timeout' if search.route_timeout else
                        'floor_observer_timeout' if not complete else
                        'floor_view_occluded' if search.tested_poses and
                            search.tested_poses<=search.occluded_poses else
                        'floor_no_route' if search.rejected else
                        'floor_missing_observation' if search.blockers else 'floor_no_observation')
                    entries[cid]['unknown_blockers']=search.blockers
                    if search.first_rejected is not None:
                        entries[cid]['first_rejected']=list(search.first_rejected)
                    if not bounded_review or reviewing:
                        self.clear_floor_view_search(cid)
                        if local_first:self.finished_floor_searches[cid]=search
                    self.observer_cache.discard_search(members)
                    no_view_clusters.append(cid)
                    if search.blockers:break
                    continue
                entries[cid]['observer_ms']=elapsed_ms
                slices=1+(resumed_slices if cid==resume else 0)
                # The global review is the last chance to find a viewpoint.
                # Keep its progress across ticks with a finite per-cluster limit.
                if not complete and not observations and slices<(4 if reviewing else 2):
                    self.floor_pending=(task_scope,failures,{key:self.nodes[key] for key in members},elapsed_ms,slices)
                    break
                self.observer_cache.discard_search(members)
                if not observations:
                    (no_view_clusters if complete else timed_out_clusters).append(cid)
                else:
                    break
            elif complete or (observations and (window is not None or floor is None)):
                self.query_visited[cid]=(revision,members,not observations)
        if bounded_floor:
            pending=(self.floor_pending is not None or
                     (floor_selection is not None and any(cid not in excluded and cid not in deferred_observer_clusters
                         for cid in self.floor_view_searches)) or
                     checked+deferred_skipped<len(prepared))
        else:
            pending=bool(evaluate_observers and query_budget and any(
                self.query_visited.get(cid,(None,None))[:2]!=(clusters[cid]['revision'],members)
                for _,cid,members in prepared))
        small_count=len(self.physical_targets(small_members))
        deferred_count=len(self.physical_targets(deferred_members))
        disconnected_count=len(self.physical_targets(disconnected_members))
        output=[row for row in output if row['id'] not in skipped]
        unresolved=[row.get('observer_distance_lower_bound',0.) for row in output
                    if not row.get('observations') and not row.get('floor_failure') and
                    not row.get('observer_deferred') and
                    not row.get('observers_complete',False)]
        if evaluate_observers and not pending:self.query_visited.clear()
        return dict(frontier_cells=sum(c['cells'] for c in clusters.values()),frontier_layer_cells=len(self.nodes),
            selection_layer=selection_layer,
            scope='local' if window is not None else 'global',
            window=list(map(float,window_size)) if window is not None else [],
            window_center=list(map(float,base)) if window is not None else [],
            deferred_floor_frontier_cells=deferred_count+disconnected_count+small_count,
            disconnected_floor_frontier_cells=disconnected_count,
            small_skipped_clusters=small_clusters,small_skipped_cells=small_count,
            low_yield_deferred_clusters=len(low_yield_clusters),
            low_yield_deferred_cells=len(self.physical_targets(low_yield_members)),
            global_first_after_local_failure_clusters=len(expanded_clusters),
            global_first_after_local_failure_cells=len(self.physical_targets(expanded_members)),
            fast_floor=fast,fast_skipped_clusters=len(deferred_clusters) if fast else 0,
            fast_skipped_cells=deferred_count if fast else 0,
            pending_review_clusters=len(reviews),reviewing=reviewing,no_view_clusters=no_view_clusters,
            deferred_review_clusters=len(review_deferred),missing_connection_clusters=len(missing_connection),
            timed_out_clusters=timed_out_clusters,scoped_frontier_cells=scoped_cells,
            query_pending=pending,query_checked_clusters=checked,observer_prepare_ms=preparation_ms,
            deferred_observer_clusters=deferred_observer_clusters,
            observer_progress=observer_progress[:32],
            pending_observer_lower_bound=min(unresolved) if unresolved else None,
            unresolved_observer_clusters=len(unresolved),
            observer_geometry_ms=geometry_ms,observer_visibility_ms=visibility_ms,
            observer_phase_ms=phase_ms,
            observer_batch=dict(engine.observer_batch_stats) if band_search and s.floor_observer_batch_enabled else {},
            clusters=output,known_surface_cells=self.known_count,safe_cells=self.safe_count,
            no_observation_clusters=sum(c['observers_evaluated'] and not c['observations'] for c in output),
            unreachable_observers=unreachable,
            observer_cache_built=self.observer_cache.built-built_before,
            query_ms=1000*(time.monotonic()-began),
            extraction_ms=self.last_work['update_ms']+1000*(time.monotonic()-began),
            index_work=dict(self.last_work),index_revision=self.revision)


def rebuild_frontiers(mapping, observation_radius=None):
    """Full rebuild oracle for regression tests, never called by production."""
    index=FrontierIndex(mapping,observation_radius)
    columns=set(mapping.column_layers)
    columns.update((x,y) for (_,x,y),_ in mapping.iter_cells(True))
    for k in mapping.layers:
        index.add_slice(k)
    index.update(columns)
    return index
