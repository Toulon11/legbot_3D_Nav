"""Native PCT A* backed by a borrowed sparse-map accessor; preserve all vertices."""
from collections import OrderedDict
from functools import partial
import time
import math
import weakref
import numpy as np
from lib import a_star
from .map_evidence import same_ground_surface
from .maximum_progress import MaximumProgress


class BlockPlanner:
    def __init__(self, mapping, wrapper_type):
        self.map = mapping
        self.wrapper_type = wrapper_type
        self.planner = a_star.Astar()
        if not hasattr(self.planner, 'init_surface_accessor'):
            raise RuntimeError('PCT surface accessor extension missing; rebuild pct_planner')
        self._intervals=hasattr(mapping,'_interval_nodes')
        self._record_cache=a_star.RecordCache() if self._intervals and hasattr(a_star,'RecordCache') else None
        mapping._native_record_cache=self._record_cache
        if self._intervals and not hasattr(self.planner,'init_interval_accessor'):
            raise RuntimeError('PCT interval accessor extension missing; rebuild pct_planner')
        self.search_nodes = 0
        self.search_diagnostics = {}
        self._failures=OrderedDict()
        self._read_blocks=set()
        self._dependency_tiles=set()
        self._progress_stops=OrderedDict()
        self._previous_routes=OrderedDict()
        # A pybind std::function must not own a bound method that owns this
        # same native planner, which would form an uncollectable cycle.
        self._reader = lambda layer, row, col, floor=None, ref=weakref.ref(self): (
            ref()._read_interval(layer,row,col,floor) if ref()._intervals else ref()._read(layer,row,col,floor))

    def commit_progress(self, target, endpoint, floor, revision):
        """Reserve only an intermediate stop actually accepted for execution."""
        key=(tuple(np.round(target,3)),floor)
        history=self._progress_stops.setdefault(key,{})
        history[tuple(np.round(endpoint,3))]=revision
        self._progress_stops.move_to_end(key)
        while len(self._progress_stops)>32:self._progress_stops.popitem(last=False)

    def _previous_prefix(self, start, target, start_check, floor, stop_check,
                         minimum_stop_ground, history, deadline, accept_goal,complete_check=None):
        """Revalidate a forward prefix of an earlier reference in today's map.

        Reuse only from the actual admitted start cell on the same support.
        No chord to an arbitrary old vertex is invented. All retained edges
        obey the native accessor's cost, step and shared-clearance conditions.
        """
        m=self.map;s=m.settings
        saved=self._previous_routes.get((tuple(np.round(target,3)),floor))
        if not saved or stop_check is None:return None
        policy=MaximumProgress(stop_check,minimum_stop_ground,history)
        xy=tuple(map(int,m.indices(start)))
        anchor=next((i for i,(key,h) in enumerate(saved)
                     if key[1:]==xy and abs(h-start_check['ground_z'])<=.02+1e-7),None)
        if anchor is None:return None
        reader=self._reader if floor is None else partial(self._reader,floor=floor)
        points=[np.asarray((*start[:2],start_check['ground_z']+.5))]
        previous=None;candidates=[];distance=0.
        validation_deadline=None if deadline is None else time.monotonic()+max(0.,deadline-time.monotonic())*.7
        for key,h in saved[anchor:]:
            if validation_deadline is not None and time.monotonic()>=validation_deadline:break
            if not(m.first_layer<=key[0]<=m.last_layer):break
            x=key[1]-int(m.lower[0]);y=key[2]-int(m.lower[1])
            if not(0<=x<m.upper[0]-m.lower[0] and 0<=y<m.upper[1]-m.lower[1]):break
            row=reader(key[0]-m.first_layer,x,y)
            if not(0<=row[0]<=20) or not math.isfinite(row[1]) or abs(row[1]-h)>.02+1e-7:break
            ceiling=row[4] if self._intervals else float('inf')
            if previous is not None:
                old_key,old_height,old_ceiling=previous
                if max(abs(key[j]-old_key[j]) for j in (1,2))>1:break
                if abs(row[1]-old_height)>s.step_max+1e-5:break
                if not(min(ceiling,old_ceiling)-max(row[1],old_height)+1e-7>=s.minimum_clearance):break
            previous=key,row[1],ceiling
            point=np.asarray((*m.position(key),row[1]))
            reference=point.copy();reference[2]+=.5
            distance+=float(np.linalg.norm(reference[:2]-points[-1][:2]))
            if np.linalg.norm(reference-points[-1])>1e-7:points.append(reference)
            if np.linalg.norm(point[:2]-start[:2])<.30:continue
            final=accept_goal and np.linalg.norm(point-target)<=.021
            score=(float(np.linalg.norm(point-target)),distance)
            candidates.append((score,len(points),point,final))
        # Check the closest validated endpoints first; do not run a full
        # parking-disk query at every 10 cm vertex on a long cached route.
        for _,count,point,final in sorted(candidates,key=lambda entry:entry[0]):
            if deadline is not None and time.monotonic()>=deadline:break
            if final and complete_check is not None and not complete_check(np.asarray(points[:count])):
                final=False
            if not policy.accepts(point,complete=final):continue
            return np.asarray(points[:count]).copy()
        return None

    def _read_interval(self, layer, row, column, floor=None):
        m=self.map
        key=(layer+m.first_layer,row+int(m.lower[0]),column+int(m.lower[1]))
        self._track_dependencies(key)
        cached=m._planning_records.get(key) if floor is None else None
        if cached is not None:
            self._track_dependencies((cached[-1],key[1],key[2]))
            return (*cached[:-1],cached[-1]-m.first_layer)
        observed=m.observed_cell(key)
        owner=layer
        if observed is not None and np.isfinite(observed['G']):
            physical=m._interval_nodes.get(key[1:],{})
            source=next((k for k,node in physical.items()
                         if node.ground_id==int(observed['g_surface_id'])),key[0])
            owner=source-m.first_layer
        result=self._read(owner,row,column,floor)
        record=(*result,math.nan,math.nan,owner+m.first_layer) if result[0]>=50 else (
            *result,float(observed['C']),float(observed['node_z']),owner+m.first_layer)
        if floor is None:m._cache_auxiliary(m._planning_records,key,record)
        return (*record[:-1],owner)

    def _track_dependencies(self, key):
        """Register a whole tile's conservative read halo once per search.

        Cache hits still depend on neighboring support/occupancy. Absolute
        layer identities survive growth below the map's first layer.
        """
        m=self.map;s=m.settings;b=s.block_size
        tile=(key[0],key[1]//b,key[2]//b)
        if tile in self._dependency_tiles:return
        self._dependency_tiles.add(tile);self._read_blocks.add(tile)
        if not self._intervals:return
        radius=max(s.inflation_kernel_size//2,
                   math.ceil((s.robot_radius+s.safety_margin)/s.resolution)+1)
        bands=math.ceil(2*s.step_max/s.slice_dh)+1
        k,bx,by=tile;halo=math.ceil(radius/b)
        self._read_blocks.update((cut,ox,oy)
            for cut in range(k-bands,k+bands+1)
            for ox in range(bx-halo,bx+halo+1)
            for oy in range(by-halo,by+halo+1))

    def _read(self, layer, row, column, floor=None):
        m = self.map
        key = (layer+m.first_layer, row+int(m.lower[0]), column+int(m.lower[1]))
        b=m.settings.block_size
        self._track_dependencies(key)
        cell = m.observed_cell(key)
        if cell is not None and cell['solid'] and m.obstacle_at(key) is not None:
            # Known blocked interval, not a support state. Native search may
            # still reach a separately measured adjacent-cut tread within
            # the step limit; this cost never reports missing evidence.
            return (50.,-100.,0.,0)
        if (cell is None or not np.isfinite(cell['G']) or
                (floor is not None and abs(cell['G']-floor[0])>floor[1]+1e-7)):
            return (1e6, -100., 0., 0)
        cost = m.planning_cost(key)
        if (cell['passage_cost']>=50 and m.tread_above_riser(*key,cell,float(cell['G'])) is not None):
            # This cut ends at the riser. Let native A* check the higher
            # measured tread as a separate neighboring state.
            k,x,y=key
            self._read_blocks.add((k+1,x//b,y//b))
            return (1e6, -100., 0., 0)
        if (cell['unknown_hard'] or cell['solid_hard']) and m.seam_candidate(key[0],float(cell['G'])):
            reach = math.ceil((m.settings.robot_radius+m.settings.safety_margin)/m.settings.resolution+.5)
            k,x,y = key
            self._read_blocks.update((cut,bx,by) for cut in (k-1,k,k+1)
                                     for bx in range((x-reach)//b,(x+reach)//b+1)
                                     for by in range((y-reach)//b,(y+reach)//b+1))
        ground, surface_id = float(cell['G']), int(cell['g_surface_id'])
        gateway = 0.
        if cost > 8 and not cell['solid'] and not cell['unknown'] and cell['inflated_terrain_cost'] >= 0:
            for sign in (-1, 1):
                other_key = (key[0]+sign, key[1], key[2])
                self._read_blocks.add((other_key[0],key[1]//b,key[2]//b))
                other = m.cell(other_key)
                if other is None or other['solid'] or other['unknown'] or not np.isfinite(other['G']):
                    continue
                other_ground = float(other['G'])
                if not same_ground_surface(surface_id, ground, int(other['g_surface_id']), other_ground):
                    continue
                if floor is not None and abs(other_ground-floor[0])>floor[1]+1e-7:
                    continue
                other_cost=m.planning_cost(other_key)
                if other_cost <= 20 and cost-other_cost > 8:
                    gateway = 2.*sign
        return (float(cost), ground, gateway, surface_id)

    def _unknown_blockers(self, blocked, goal_height):
        m = self.map
        for (k, x, y), parent_height in blocked.items():
            cell = m.cell((k, x, y))
            height = min(parent_height+m.settings.step_max,
                         max(parent_height-m.settings.step_max, goal_height))
            # A failed compatibility cut may be below an already measured
            # neighboring tread. Diagnose that physical node's footprint;
            # otherwise the real missing strip is lost behind a cut alias.
            if self._intervals:
                actual=m.footprint_support(k,x,y,parent_height)
                if (actual is not None and not actual['unknown'] and
                        np.isfinite(actual['G']) and
                        abs(float(actual['G'])-parent_height)<=m.settings.step_max+1e-7):
                    physical=m._interval_nodes.get((x,y),{})
                    k=next((owner for owner,node in physical.items()
                            if node.ground_id==int(actual['g_surface_id'])),k)
                    cell=actual;height=float(actual['G'])
            if cell is None or cell['unknown'] or not np.isfinite(cell['G']) or cell['solid']:
                yield from m.unknown_blockers(k,[(x,y)],height)
            elif cell['unknown_hard'] or cell['solid_hard']:
                unknown,solid,_=m.footprint_conflicts(m.position((k,x,y)),k,separate=True)
                yield from m.unknown_blockers(k,unknown | solid,height)

    def plan(self, start, target, optimize=False, *, start_check=None, goal_check=None, floor=None,
             collect_blockers=False, dense=False, deadline=None, allow_partial=False, stop_check=None,
             accept_goal=True, minimum_stop_ground=None,complete_check=None):
        if optimize:
            raise ValueError('online PCT preserves native A* geometry; GPMP is disabled')
        m = self.map
        # Adapter calls pass the checks made under this same map read lock.
        # Direct callers use ground coordinates (reference height zero).
        if start_check is None:
            start_check = m.point_safe_check(start, 0., floor=floor)
        if goal_check is None:
            goal_check = m.point_safe_check(target, 0.,floor=floor)
        starts = list(start_check.get('safe_layers', [start_check['layer']] if start_check['ready'] else []))
        goals = list(goal_check.get('safe_layers', [goal_check['layer']] if goal_check['ready'] else []))
        if allow_partial and not goals:
            goals=[int(math.floor((target[2]-m.settings.origin_z)/m.settings.slice_dh))+1]
        self.search_nodes = 0
        self.search_diagnostics = dict(admitted_start_layer=start_check['layer'],
            admitted_goal_layer=goal_check['layer'], start_layers=starts, goal_layers=goals,
            attempts=[], selected_start_layer=None, selected_goal_layer=None)
        if not starts or not goals:
            return None
        shape = m.upper-m.lower
        if max(shape) > np.iinfo(np.int32).max:
            raise ValueError('pct_native_coordinate_limit')
        if m.last_layer-m.first_layer+1 > m.settings.max_cells//m.settings.block_size**2:
            raise ValueError('pct_native_layer_limit')
        a = m.indices(start)-m.lower
        b = m.indices(target)-m.lower
        start_column = tuple(map(int, m.indices(start)))
        anchor_xy = m.position((0, *start_column))
        needs_start_anchor = dense and math.dist(start[:2], anchor_xy) > 1e-7
        if not allow_partial and not collect_blockers and not m.connectivity.possible(m.indices(start),m.indices(target)):
            self.search_diagnostics['prefilter']='disconnected_xy_projection'
            return None
        cache_key=(tuple(a),tuple(b),tuple(starts),tuple(goals),tuple(m.lower),tuple(m.upper),
                   m.first_layer,m.last_layer,floor,collect_blockers)
        if m.settings.continuous_stances:
            # Different continuous endpoints can share one native grid node;
            # a failed connector must not poison its neighboring candidate.
            cache_key+=(tuple(map(float,start)),tuple(map(float,target)))
        versions=m.planning_block_versions
        cached=None if allow_partial else self._failures.get(cache_key)
        if cached is not None:
            dependencies, blocker_records, revision = cached
            if (not collect_blockers or m.revision==revision) and all(
                    versions.get(key,0)==version for key,version in dependencies.items()):
                self.search_diagnostics['cached_disconnection']=True
                if collect_blockers:
                    self.search_diagnostics['unknown_blockers']=blocker_records
                return None
            del self._failures[cache_key]
        budget=m.settings.planning_budget_seconds
        limit=time.monotonic()+budget
        deadline=limit if deadline is None else min(deadline,limit)
        self._read_blocks.clear()
        self._dependency_tiles.clear()
        # Try the lowest-cost admitted surfaces first, preferring their common
        # upper cuts. Each native search still sees every cut.
        pairs = [(first, last) for first in starts for last in goals]
        primary = (start_check['layer'], goal_check['layer'])
        higher_ground = max(start_check['ground_z'], goal_check.get('ground_z',float(target[2])))
        start_equivalent = set(start_check.get('equivalent_safe_layers',starts))
        goal_equivalent = set(goal_check.get('equivalent_safe_layers',goals))
        upper_common = {(layer, layer) for layer in set(starts) & set(goals)
                        if m.settings.origin_z+layer*m.settings.slice_dh > higher_ground+1e-7}
        pairs.sort(key=lambda pair: (pair[0] not in start_equivalent or pair[1] not in goal_equivalent,
                                    pair not in upper_common, pair[0] if pair in upper_common else 0,
                                    pair != primary, pair[0] != pair[1], abs(pair[0]-pair[1]),
                                    starts.index(pair[0]), goals.index(pair[1])))
        reader=self._reader if floor is None else partial(self._reader,floor=floor)
        if self._record_cache is not None:self._record_cache.begin(repr(floor),m.settings.block_size)
        blockers = {}
        progress_key=(tuple(np.round(target,3)),floor)
        history=self._progress_stops.get(progress_key,{}) if allow_partial else {}
        stopping=MaximumProgress(stop_check,minimum_stop_ground,history)
        # Reserve a small part of the same request budget for revalidating a
        # cached prefix, only when one exists. Full search still runs first.
        prefix_budget=min(.05,max(0.,deadline-time.monotonic())*.1) if (
            allow_partial and progress_key in self._previous_routes) else 0.
        search_deadline=deadline-prefix_budget
        def can_stop(k,x,y):
            key=(k+m.first_layer,x+int(m.lower[0]),y+int(m.lower[1]))
            cell=m.observed_cell(key)
            if cell is None or not np.isfinite(cell['G']):return False
            point=np.asarray((*m.position(key),float(cell['G'])))
            return stopping.accepts(point)
        radius = m.settings.robot_radius+m.settings.safety_margin
        self.planner.set_blocked_edge_radius(int(np.ceil(3*radius/m.settings.resolution)) if collect_blockers else 0)
        self.planner.set_surface_step_limit(m.settings.step_max)
        fallback=None;fallback_distance=float('inf')
        complete=False
        for first, last in pairs:
            began = time.monotonic()
            remaining=search_deadline-began
            if remaining <= 0:
                self.search_diagnostics['timed_out']=True
                break
            if self._record_cache is not None and hasattr(self.planner,'init_cached_interval_accessor'):
                self.planner.init_cached_interval_accessor(20.,m.last_layer-m.first_layer+1,
                    int(shape[0]),int(shape[1]),m.settings.resolution,1.,reader,self._record_cache,
                    m.first_layer,int(m.lower[0]),int(m.lower[1]))
            else:
                initialize=self.planner.init_interval_accessor if self._intervals else self.planner.init_surface_accessor
                initialize(20., m.last_layer-m.first_layer+1,
                    int(shape[0]), int(shape[1]), m.settings.resolution, 1., reader)
            if self._intervals:self.planner.set_passage_clearance(m.settings.minimum_clearance)
            remaining=search_deadline-time.monotonic()
            if remaining <= 0:
                self.search_diagnostics['timed_out']=True
                break
            self.planner.set_time_limit(remaining)
            same = accept_goal and goal_check['ready'] and np.array_equal(a, b) and first == last
            # Native A* accepts [layer,column,row], and exports [layer,row,column].
            start_index=np.asarray([first-m.first_layer,a[1],a[0]],dtype=np.int32)
            goal_index=np.asarray([last-m.first_layer,b[1],b[0]],dtype=np.int32)
            search_started=time.perf_counter()
            found = same or (self.planner.search_towards(start_index,goal_index,float(target[2]),can_stop,
                                                       accept_goal and goal_check['ready'])
                if allow_partial else self.planner.search(start_index,goal_index))
            search_ms=1000*(time.perf_counter()-search_started)
            nodes = 0 if same else self.planner.get_search_node_count()
            self.search_nodes += nodes
            if self._record_cache is not None:
                for k,bx,by in self._record_cache.read_tiles():
                    self._track_dependencies((k,bx*m.settings.block_size,by*m.settings.block_size))
                self.search_diagnostics['native_records']=self._record_cache.stats()
            self.search_diagnostics['attempts'].append(dict(start_layer=first, goal_layer=last,
                found=bool(found), search_nodes=nodes, search_ms=search_ms, timed_out=bool(self.planner.timed_out()),
                planning_ms=1000*(time.monotonic()-began)))
            if self.planner.timed_out():self.search_diagnostics['timed_out']=True
            if found:
                candidate=[(*start[:2],start_check['ground_z']+.5)]
                if needs_start_anchor and not same:
                    # Native get_result_matrix() omits its start vertex. Keep
                    # the actual-pose -> grid-anchor -> first-edge geometry;
                    # otherwise an off-grid body is shortcut to the next node.
                    anchor = (first, *start_column)
                    candidate.append((*anchor_xy, float(m.observed_cell(anchor)['G'])+.5))
                for k,x,y in (() if same else self.planner.get_result_matrix()):
                    key=(int(k+m.first_layer),int(x+m.lower[0]),int(y+m.lower[1]))
                    candidate.append((*m.position(key),float(m.observed_cell(key)['G'])+.5))
                if complete_check is None or complete_check(np.asarray(candidate)):
                    self.search_diagnostics.update(selected_start_layer=first, selected_goal_layer=last)
                    complete=True
                    break
                self.search_diagnostics['complete_rejected']=True
                if allow_partial and not same and deadline-time.monotonic()>0.:
                    self.planner.select_maximum_progress(start_index,goal_index,float(target[2]),
                        can_stop,deadline-time.monotonic())
                elif deadline-time.monotonic()<=0.:
                    self.search_diagnostics['timed_out']=True
            partial_cells=self.planner.get_partial_result_matrix() if allow_partial and not (found and same) else ()
            if collect_blockers:
                for k, x, y, parent_k, parent_x, parent_y in self.planner.get_blocked_edges().values():
                    key = (k+m.first_layer, x+int(m.lower[0]), y+int(m.lower[1]))
                    parent = m.observed_cell((parent_k+m.first_layer, parent_x+int(m.lower[0]), parent_y+int(m.lower[1])))
                    if parent is not None and np.isfinite(parent['G']):
                        blockers.setdefault(key, float(parent['G']))
            if self.planner.timed_out() and not allow_partial:
                self.search_diagnostics['timed_out']=True
                if collect_blockers:
                    self.search_diagnostics['encountered_unknown']=m.merge_unknown_blockers(
                        self._unknown_blockers(blockers,target[2]),start)
                    self.search_diagnostics['unknown_blockers']=[]
                return None
            if allow_partial and len(partial_cells):
                # A native search offers a partial only after its full search
                # fails. Keep it while trying the other admitted endpoint
                # pairs; a later complete route always takes precedence.
                k,x,y=map(int,np.rint(partial_cells[-1]))
                key=(k+m.first_layer,x+int(m.lower[0]),y+int(m.lower[1]))
                endpoint=np.asarray((*m.position(key),float(m.observed_cell(key)['G'])))
                distance=float(np.linalg.norm(endpoint-target))
                if distance<fallback_distance:
                    fallback=(np.asarray(partial_cells).copy(),first,last)
                    fallback_distance=distance
                # Keep searching other admitted anchors within the same
                # budget; even when final parking is unknown they can expose
                # a reachable stop closer to the original target.
        previous_points=None
        if not complete and allow_partial:
            previous_points=self._previous_prefix(start,target,start_check,floor,stop_check,
                                                  minimum_stop_ground,history,deadline,
                                                  accept_goal and goal_check['ready'],complete_check)
            if previous_points is not None and fallback is not None:
                saved_cells,_,_=fallback
                k,x,y=map(int,np.rint(saved_cells[-1]))
                key=(k+m.first_layer,x+int(m.lower[0]),y+int(m.lower[1]))
                row=m.observed_cell(key)
                endpoint=np.asarray((*m.position(key),float(row['G'])))
                old_end=previous_points[-1].copy();old_end[2]-=.5
                if np.linalg.norm(old_end-target)>=np.linalg.norm(endpoint-target)-1e-7:
                    previous_points=None
            if previous_points is not None:
                first,last=start_check['layer'],goal_check['layer']
                old_end=previous_points[-1].copy();old_end[2]-=.5
                complete=bool(accept_goal and goal_check['ready'] and np.linalg.norm(old_end-target)<=.021 and
                              (complete_check is None or complete_check(previous_points)))
                self.search_diagnostics['route_source']='revalidated_previous_route'
                self.search_diagnostics.update(selected_start_layer=first,selected_goal_layer=last)
                if not complete:
                    fallback=(None,first,last)
                    self.search_diagnostics['partial_source']='revalidated_previous_route'
        if not complete and fallback is not None:
            partial_cells,first,last=fallback
            same=False
            self.search_diagnostics.update(partial=True,selected_start_layer=first,selected_goal_layer=last,
                complete_failure='goal_acceptance' if self.search_diagnostics.get('complete_rejected') else
                                 'goal_admission' if not accept_goal or not goal_check['ready'] else
                                 'timeout' if self.search_diagnostics.get('timed_out') or self.planner.timed_out() else
                                 'disconnected')
        elif not complete:
            if collect_blockers:
                heading = np.asarray(target[:2])-start[:2]
                length = np.linalg.norm(heading)
                if length > 0.:
                    heading /= length
                side = np.array([-heading[1], heading[0]])
                radius = m.settings.robot_radius+m.settings.safety_margin
                missing = m.merge_unknown_blockers(
                    (p for p in self._unknown_blockers(blockers,target[2])
                     if abs(side@(np.asarray(p[:2])-start[:2])) <= radius+m.settings.resolution), start)
                if self.search_diagnostics.get('timed_out'):
                    self.search_diagnostics['encountered_unknown']=missing
                    self.search_diagnostics['unknown_blockers']=[]
                else:self.search_diagnostics['unknown_blockers']=missing
            if not self.search_diagnostics.get('timed_out'):
                self._failures[cache_key]=({key:versions.get(key,0) for key in self._read_blocks},
                                           self.search_diagnostics.get('unknown_blockers', []),m.revision)
                self._failures.move_to_end(cache_key)
                while len(self._failures)>128:self._failures.popitem(last=False)
            return None
        if same:
            key = (last, *map(int, m.indices(target)))
            return np.asarray([m.position(key)+[m.observed_cell(key)['G']+.5]])
        partial_route=self.search_diagnostics.get('partial',False)
        cells = np.rint([] if previous_points is not None else
                       partial_cells if partial_route else self.planner.get_result_matrix()).astype(np.int64)
        # Restore the native start for both complete and partial routes. It
        # is a reference vertex, not another intermediate stopping task.
        points = []
        if needs_start_anchor and previous_points is None and len(cells):
            anchor = (first, *start_column)
            points.append(anchor_xy + [float(m.observed_cell(anchor)['G'])+.5])
        for k, x, y in cells:
            key = (int(k+m.first_layer), int(x+m.lower[0]), int(y+m.lower[1]))
            points.append(m.position(key)+[float(m.observed_cell(key)['G'])+.5])
        if previous_points is not None:
            points=previous_points
        if len(points)==0:
            return None
        points = np.asarray(points)
        if partial_route:
            endpoint=points[-1].copy();endpoint[2]-=.5
            nearby={key:height for key,height in blockers.items()
                    if np.linalg.norm(m.position(key)-endpoint[:2])<=2.}
            missing=list(self._unknown_blockers(nearby,endpoint[2]))
            heading=np.asarray(target[:2])-endpoint[:2]
            length=float(np.linalg.norm(heading))
            if length>1e-7:
                heading/=length
                side=np.asarray([-heading[1],heading[0]])
                reach=radius+.15+m.settings.resolution
                forward=[p for p in missing if
                         abs(side@(np.asarray(p[:2])-endpoint[:2]))<=reach and
                         heading@(np.asarray(p[:2])-endpoint[:2])>=-radius]
                # Prefer the recorded footprint toward the unfinished goal;
                # nearby rail boundaries must not consume the 12-target cap.
                # Off-axis evidence remains available when no forward gap exists.
                if forward:missing=forward
            self.search_diagnostics['unknown_blockers']=m.merge_unknown_blockers(
                missing,endpoint)
        if allow_partial and previous_points is None:
            # Keep the actual admitted anchor in the reference, including
            # when A* returns only one new vertex before a stopping point.
            points=np.vstack((np.asarray((*start[:2],start_check['ground_z']+.5)),points))
        if complete and previous_points is None and len(cells)<=8192:
            saved=[((first,*map(int,m.indices(start))),start_check['ground_z'])]
            for k,x,y in cells:
                key=(int(k+m.first_layer),int(x+m.lower[0]),int(y+m.lower[1]))
                saved.append((key,float(m.observed_cell(key)['G'])))
            self._previous_routes[progress_key]=saved
            self._previous_routes.move_to_end(progress_key)
            while len(self._previous_routes)>16:self._previous_routes.popitem(last=False)
        # Every native edge was checked in this map version. RDP would
        # introduce new, unchecked chords across corners and stair treads.
        return points
