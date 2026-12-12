"""No-progress search must yield without retiring physical frontier tasks."""
import unittest
from unittest.mock import patch
import numpy as np

from legbot_exploration.fixed_layer_map import FixedLayerMap,MapSettings
from legbot_exploration.pct_frontier_index import FloorViewSearch


class ObserverNoProgressTest(unittest.TestCase):
    def mapping(self):
        m=FixedLayerMap(MapSettings(resolution=.2,maturity_min_points=1,robot_radius=0.,safety_margin=0.,
            traversability_kernel_size=3,inflation_kernel_size=1,floor_observation_band_search=True))
        m.integrate([(x*.2,y*.2,z) for x in range(-12,13) for y in range(-12,13)
                     if (x,y) not in {(0,0),(5,0)} for z in (0.,2.8)],sensor_origin=(0.,-1.,.32))
        m.build();return m

    def run_search(self,changing=False):
        m=self.mapping();index=m.frontier_index
        clock=[100.];stalled=[None];calls=[];states=[];results=[]
        def observe(*args,**kwargs):
            state=kwargs['direction_search'];cid=state.cluster;calls.append(cid)
            if stalled[0] is None:stalled[0]=cid
            if cid==stalled[0]:
                state.tested_poses.add((.8,len(calls) if changing else 0.,0.))
                states.append(state);index.observer_cache.pending=True;clock[0]+=2.;return []
            point=(-.8,-.8,0.);index.observer_cache.pending=False
            index.observer_cache.last_views={point:dict(gain=1,yaw=0.)};return [list(point)]
        options=dict(base=(0.,-1.,0.),floor=(0.,.08),query_budget=.2,
                     floor_selection=(None,None,.15,1.5,1.,.2))
        with patch('legbot_exploration.pct_frontier_index.time.monotonic',side_effect=lambda:clock[0]),\
             patch.object(index,'_observers',side_effect=observe):
            for _ in range(20):
                result=index.query(**options);results.append(result)
                if any(row.get('observations') for row in result['clusters']):break
        return m,index,clock,stalled[0],calls,states,results,options

    def test_stalled_first_cluster_yields_to_another_without_manual_exclusion(self):
        m,index,clock,cid,calls,states,results,options=self.run_search()
        self.assertLess(len(results),8)
        self.assertTrue(any(row.get('observations') for row in results[-1]['clusters']))
        self.assertNotEqual(calls[-1],cid)
        self.assertTrue(all(state is states[0] for state in states))
        self.assertEqual(len(states[0].tested_poses),1)
        self.assertTrue(any(cid in r['deferred_observer_clusters'] for r in results))
        self.assertFalse(index.floor_blacklist);self.assertFalse(index.floor_known_barriers)
        self.assertTrue(any(search is states[0] for search in index.floor_deferred_searches.values()))

    def test_real_internal_progress_can_continue_past_total_work_budget(self):
        m,index,clock,cid,calls,states,results,_=self.run_search(changing=True)
        self.assertEqual(len(results),20)
        self.assertGreater(clock[0]-100.,30.)
        self.assertEqual(len(states[-1].tested_poses),20)
        self.assertTrue(all(not r['deferred_observer_clusters'] for r in results))
        self.assertFalse(index.floor_blacklist)

    def test_cooldown_reopens_only_for_local_geometry_or_real_movement(self):
        m,index,clock,cid,calls,states,results,options=self.run_search()
        state=states[0]
        with patch('legbot_exploration.pct_frontier_index.time.monotonic',side_effect=lambda:clock[0]):
            self.assertTrue(index.deferred_floor_observer(state,options['base']))
            # A new frame/global revision or remote map update is not a local
            # visibility improvement and must not undo the cooldown.
            m.planning_block_versions[0,999,999]=9
            self.assertTrue(index.deferred_floor_observer(state,(.001,-1.,0.)))
            key=next(iter(state.deferred_evidence[1]))[0]
            m.planning_block_versions[key]=m.planning_block_versions.get(key,0)+1
            self.assertFalse(index.deferred_floor_observer(state,options['base']))
            self.assertEqual(state.no_progress_slices,0)
            self.assertEqual(len(state.tested_poses),1)
            state.deferred_until=clock[0]+5.;state.deferred_evidence=index.floor_observer_evidence(state)
            self.assertFalse(index.deferred_floor_observer(state,(.2,-1.,0.)))

    def test_all_deferred_is_distinct_from_a_completed_observation_search(self):
        m,index,clock,cid,calls,states,results,options=self.run_search()
        excluded=set(index.physical_tasks()[0])-{cid}
        with patch('legbot_exploration.pct_frontier_index.time.monotonic',side_effect=lambda:clock[0]),\
             patch.object(index,'_observers',side_effect=AssertionError('cooldown must not redo work')):
            result=index.query(**options,excluded_clusters=excluded)
        self.assertIn(cid,result['deferred_observer_clusters'])
        self.assertFalse(result['query_pending'])
        self.assertIsNone(result['pending_observer_lower_bound'])
        self.assertFalse(any(row.get('floor_failure') for row in result['clusters']))
        self.assertFalse(index.floor_blacklist)

    def test_invalid_progress_parameters(self):
        for options in (dict(floor_observer_no_progress_slices=0),dict(floor_observer_no_progress_slices=True),
                        dict(floor_observer_no_progress_seconds=0),dict(floor_observer_retry_seconds=-1)):
            with self.assertRaisesRegex(ValueError,'observer_progress'):
                MapSettings(**options)

    def test_changing_revisions_do_not_starve_unchecked_stations(self):
        for last_safe in (False,True):
            m=self.mapping();index=m.frontier_index;cache=index.observer_cache
            poses=[(.8+.1*i,0.,0.) for i in range(12)]
            state=FloorViewSearch(1,(),{},band_search=True)
            state.band_scores={p:(0,i) for i,p in enumerate(poses)}
            state.direction_poses=tuple(poses)
            search=dict(scores={p:1 for p in poses})
            clock=[100.];revision=[0];tested=[];result=[]
            def admit(body,*args,**kwargs):
                tested.append(tuple(body));clock[0]+=.06
                return dict(views={body:dict(gain=1,yaw=0.)} if last_safe and
                    abs(body[0]-poses[-1][0])<1e-7 else {},rays={},unknown_blockers=[])
            with patch('legbot_exploration.pct_frontier_observers.time.monotonic',side_effect=lambda:clock[0]):
                for _ in range(15):
                    revision[0]+=1;cache.pending=False;deadline=clock[0]+.05
                    result=cache._safe_views(poses,dict.fromkeys(poses,1.),np.array([[0.,0.,0.]]),[],
                        search,(admit,lambda *args:(.5,1.,revision[0]),.15,True),set(),1,deadline,
                        None,clock[0],lambda p:p,None,True,state)
                    if result or not cache.pending:break
            self.assertEqual(len(state.tested_poses),12)
            self.assertEqual(len(tested),12,'the failed prefix consumed another slice')
            self.assertEqual(result,[list(poses[-1])] if last_safe else [])
            self.assertFalse(state.band_pass_rejected,'completed pass must release temporary negatives')

    def test_cursor_never_reuses_a_changed_positive_as_safe(self):
        m=self.mapping();index=m.frontier_index;cache=index.observer_cache
        pose=(.8,0.,0.);state=FloorViewSearch(1,(),{},band_search=True)
        state.band_scores={pose:(0,0)};state.direction_poses=(pose,)
        state.direction_results[pose]=(1,dict(gain=1,yaw=0.),{},[])
        checked=[]
        def reject(*args,**kwargs):
            checked.append(True);return dict(views={},rays={},unknown_blockers=[])
        result=cache._safe_views([pose],{pose:1},np.array([[0.,0.,0.]]),[],dict(scores={pose:1}),
            (reject,lambda *args:(.5,1.,2),.15,True),set(),1,None,None,0.,lambda p:p,None,True,state)
        self.assertFalse(result);self.assertTrue(checked)

    def test_equal_distance_cached_view_cannot_block_remaining_station(self):
        m=self.mapping();index=m.frontier_index;cache=index.observer_cache
        first=(1.2,0.,0.);other=(0.,1.2,0.)
        state=FloorViewSearch(1,(),{},band_search=True)
        state.band_scores={first:(0,1.2),other:(0,1.2)}
        state.direction_poses=(first,other)
        # This cached safe view is visited first by coarse-representative
        # order but would be withheld by the exact prefix order.
        state.direction_results[first]=(1,dict(gain=1,yaw=0.),{},[])
        tested=[]
        def admit(body,*args,**kwargs):
            tested.append(tuple(body[:2]))
            return dict(views={},rays={},unknown_blockers=[])
        result=cache._safe_views([first,other],{first:1.2,other:1.2},np.array([[0.,0.,0.]]),[],
            dict(scores={first:1,other:1}),(admit,lambda *args:(.5,1.,1),.15,True),
            set(),1,None,None,0.,lambda p:p,None,True,state)
        self.assertEqual(tested,[other[:2]])
        self.assertEqual(result,[list(first)])
        self.assertFalse(cache.pending)

    def test_stationary_precheck_cannot_restart_on_every_odom_jitter(self):
        m=self.mapping();index=m.frontier_index;cache=index.observer_cache
        members={key for key in index.nodes if key[1:3]==(0,0)}
        state=FloorViewSearch(1,(),{key:index.nodes[key] for key in members},band_search=True)
        with patch.object(cache,'_current_stance',return_value=[]) as current,\
             patch.object(cache,'candidates',return_value=np.array([[.8,0.,0.,.8,0.,1.]])),\
             patch.object(cache,'_safe_views',return_value=[]):
            for x in (0.,.001,-.001,.002):
                cache.select(members,base=np.array((x,-1.,0.)),minimum_distance=.5,
                    floor=(0.,.08),admission=(None,None,.15,True),direction_search=state)
            self.assertEqual(current.call_count,1)
            cache.select(members,base=np.array((.2,-1.,0.)),minimum_distance=.5,
                floor=(0.,.08),admission=(None,None,.15,True),direction_search=state)
            self.assertEqual(current.call_count,2)
            tile=next(iter(index.floor_observer_evidence(state)[1]))[0]
            m.planning_block_versions[tile]=1
            cache.select(members,base=np.array((.2,-1.,0.)),minimum_distance=.5,
                floor=(0.,.08),admission=(None,None,.15,True),direction_search=state)
            self.assertEqual(current.call_count,3)


if __name__=='__main__':unittest.main()
