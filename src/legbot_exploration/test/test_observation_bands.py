"""Candidate coverage, boundary identity, evidence and continuation contracts."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from legbot_exploration.fixed_layer_map import FixedLayerMap, MapSettings
from legbot_exploration.pct_frontier_index import Boundary, FloorViewSearch
from legbot_exploration.pct_observation_bands import boundary_sections, observation_bands


def boundary(cells, resolution=.2, **settings):
    s = MapSettings(resolution=resolution, **settings)
    nodes = {(0, x, y, (0, 0, 0)): Boundary(0., ((x+1, y, 0., 1),)) for x, y in cells}
    return SimpleNamespace(map=SimpleNamespace(settings=s), nodes=nodes, radius=2.)


def candidates(points):
    return np.asarray([(*p, 1., 0., 1.) for p in points], dtype=float).reshape(-1, 6)


class ObservationBandsTest(unittest.TestCase):
    def test_sections_cover_large_cluster_once_and_use_arc_members_as_centers(self):
        index = boundary([(0, y) for y in range(50)])
        sections = boundary_sections(index, index.nodes)
        self.assertGreater(len(sections), 1)
        keys = [key for section in sections for key in section['keys']]
        self.assertEqual(len(keys), len(set(keys)))
        self.assertEqual(set(keys), set(index.nodes))
        for section in sections:
            self.assertLessEqual(section['length'], 3.+1e-8)
            self.assertTrue(any(np.array_equal(section['center'], p) for p in section['xyz']))

    def test_turns_and_branches_are_split(self):
        index = boundary([(0, y) for y in range(5)]+[(x, 4) for x in range(1, 5)])
        sections = boundary_sections(index, index.nodes)
        self.assertGreaterEqual(len(sections), 2)
        self.assertEqual(sum(len(s['keys']) for s in sections), len(index.nodes))

    def test_offsets_keep_arrival_reserve_and_observed_side_at_both_resolutions(self):
        for resolution in (.1, .2):
            index = boundary([(0, 0)], resolution)
            data = candidates([(.4, 0., 0.), (.9, 0., 0.), (-.9, 0., 0.), (1.9, 0., 0.)])
            ordered, scores, diagnostic = observation_bands(index, index.nodes, data, (0., -1., 0.), .15)
            self.assertEqual(ordered, [(.9, 0., 0.)])
            self.assertEqual(scores[(.9, 0., 0.)], (0, .9))
            self.assertAlmostEqual(diagnostic['offsets'][0], .5+.15+resolution/math.sqrt(2.))
            self.assertEqual(len(diagnostic['offsets']), 3)

    def test_fine_grid_points_between_lines_are_retained_in_exact_distance_order(self):
        index = boundary([(0, 0)])
        data = candidates([(1.4, 0., 0.), (.9, .2, 0.), (.9, 0., 0.), (1.03, .03, 0.)])
        ordered, scores, _ = observation_bands(index, index.nodes, data, None, .15)
        self.assertEqual(ordered[0], (.9, 0., 0.))
        self.assertIn((1.03, .03, 0.), ordered)
        self.assertEqual([scores[p][1] for p in ordered], sorted(scores[p][1] for p in ordered))

    def test_other_height_does_not_supply_a_boundary_or_authorize_stations(self):
        index = boundary([(0, 0)])
        ordered, _, _ = observation_bands(index, index.nodes, candidates([(.9, 0., 1.)]), None, .15)
        self.assertEqual(ordered, [])

    def test_lidar_range_and_empty_band_do_not_create_support(self):
        index = boundary([(0, 0)], ground_lidar_max_range=.6)
        ordered, _, _ = observation_bands(index, index.nodes, candidates([(.9, 0., 0.)]), None, .15)
        self.assertEqual(ordered, [])

    def test_invalid_band_configuration_is_rejected(self):
        for fields in (dict(floor_band_count=1), dict(floor_band_count=6),
                       dict(floor_band_min_distance=-1.), dict(floor_band_sample_spacing=0.),
                       dict(floor_band_view_batch=0), dict(floor_band_section_length=0.)):
            with self.assertRaisesRegex(ValueError, 'observation_bands'):
                MapSettings(**fields)

    def test_search_radius_is_configurable_and_not_the_sensor_range(self):
        m = FixedLayerMap(MapSettings(observation_search_radius=3.5))
        self.assertEqual(m.frontier_index.radius, 3.5)
        self.assertEqual(m.settings.ground_lidar_max_range, 12.)

    def mapping(self):
        m = FixedLayerMap(MapSettings(resolution=.2, maturity_min_points=1,
            robot_radius=0., safety_margin=0., traversability_kernel_size=3,
            inflation_kernel_size=1, floor_observation_band_search=True, floor_band_view_batch=3))
        m.integrate([(x*.2, y*.2, z) for x in range(-9, 10) for y in range(-9, 10)
                     if (x, y)!=(0, 0) for z in (0., 2.8)], sensor_origin=(0., 0., .32))
        m.build()
        return m

    def test_failed_center_spreads_laterally_and_radially_without_retiring_cluster(self):
        m = self.mapping(); index = m.frontier_index; cache = index.observer_cache
        data = candidates([(.8, 0., 0.), (.8, .2, 0.), (1.2, 0., 0.)])
        tested = []
        def admit(body, *args, **kwargs):
            tested.append(tuple(body[:2]))
            if body[0] < 1.:
                return dict(views={}, rays={}, unknown_blockers=[], rejections={'lidar_occluded': 1})
            return dict(views={body: dict(gain=1, yaw=0.)}, rays={}, unknown_blockers=[])
        limits = (admit, lambda *args: (.5, 1., 1), .15, 2., 4., .2)
        allowed = {index.task_id(key) for key in index.by_column[(0, 0)]}
        excluded = set(index.physical_tasks()[0])-allowed
        with patch.object(cache, 'candidates', return_value=data), patch.object(
                index.observation_model, '_visibility_view', return_value=dict(gain=1)):
            result = index.query((0., -1., 0.), floor=(0., .08), floor_selection=limits,
                                 query_budget=2., excluded_clusters=excluded)
        rows = [row for row in result['clusters'] if row.get('band_search')]
        self.assertTrue(rows)
        self.assertEqual(tested[:3], [(.8, 0.), (.8, .2), (1.2, 0.)])
        self.assertEqual(rows[0]['observations'], [[1.2, 0., 0.]])
        self.assertEqual(rows[0]['observation_band_scores'], [[0, 1.2]])
        self.assertFalse(index.floor_known_barriers)

    def test_parking_and_visibility_are_not_replaced_by_band_geometry(self):
        m = self.mapping(); index = m.frontier_index
        # Ordinary navigation still runs the real full arrival-footprint check.
        engine = index.observation_model.pose_search
        with patch.object(engine, '_arrival_area', wraps=engine._arrival_area) as parking:
            index.query((0., -1., 0.), floor=(0., .08), query_budget=2.,
                        floor_selection=(engine.observation_poses, lambda *args: (.5, 1., 1), .15, 2., 4., .2))
        self.assertTrue(parking.called)

    def test_budget_exhaustion_preserves_search_without_blacklisting(self):
        m = self.mapping(); index = m.frontier_index
        now = 50.
        seen = []
        def unfinished(*args, **kwargs):
            nonlocal now
            state = kwargs['direction_search']
            seen.append(state)
            state.tested_poses.add((.8, 0., 0.))
            index.observer_cache.pending = True
            now += 2.  # Exhaust the cumulative work window, not the candidates.
            return []
        options = dict(base=(0., -1., 0.), floor=(0., .08), query_budget=.2,
                       floor_selection=(None, None, .15, 1.5, 1., .2))
        with patch('legbot_exploration.pct_frontier_index.time.monotonic', side_effect=lambda: now), patch.object(
                index, '_observers', side_effect=unfinished):
            first = index.query(**options)
            second = index.query(**options)
        self.assertTrue(first['query_pending'])
        self.assertTrue(second['query_pending'])
        self.assertIs(seen[0], seen[1])
        self.assertTrue(all(not row.get('floor_failure') for row in first['clusters']))
        self.assertFalse(index.floor_known_barriers)
        self.assertFalse(index.floor_blacklist)

    def test_unfinished_clusters_report_a_conservative_station_distance_bound(self):
        m=self.mapping();index=m.frontier_index;base=np.array((0.,-5.,0.))
        def pending(*args,**kwargs):
            index.observer_cache.pending=True
            return []
        with patch.object(index,'_observers',side_effect=pending):
            result=index.query(base,floor=(0.,.08),query_budget=.2,
                floor_selection=(None,None,.15,1.5,1.,.2))
        self.assertGreater(result['unresolved_observer_clusters'],0)
        self.assertIsNotNone(result['pending_observer_lower_bound'])
        for row in result['clusters']:
            estimate=max(0.,np.linalg.norm(np.asarray(row['frontier'])[:2]-base[:2])-index.radius)
            self.assertAlmostEqual(row['observer_distance_lower_bound'],estimate)
            self.assertLessEqual(result['pending_observer_lower_bound'],estimate+1e-8)

    def test_retained_success_is_not_rejected_or_settled_when_other_stations_exhaust(self):
        m=self.mapping();index=m.frontier_index;cache=index.observer_cache
        allowed={index.task_id(key) for key in index.by_column[(0,0)]}
        excluded=set(index.physical_tasks()[0])-allowed
        data=candidates([(.8,0.,0.),(.8,.2,0.)])
        def admit(body,*args,**kwargs):
            return dict(views={body:dict(gain=1,yaw=0.)},rays={},unknown_blockers=[])
        options=dict(base=(0.,-1.,0.),floor=(0.,.08),query_budget=2.,excluded_clusters=excluded,
                     floor_selection=(admit,lambda *args:(.5,1.,1),.15,2.,4.,.2))
        with patch.object(cache,'candidates',return_value=data),patch.object(
                index.observation_model,'_visibility_view',return_value=dict(gain=1)):
            first=next(row for row in index.query(**options)['clusters'] if row.get('band_search'))
            state=index.floor_view_searches[first['id']]
            state.compared_poses.update(tuple(p) for p in first['observations'])
            second=next(row for row in index.query(**options)['clusters'] if row['id']==first['id'])
        self.assertEqual(second['observations'],[])
        self.assertTrue(second['comparison_exhausted'])
        self.assertNotIn('floor_failure',second)
        self.assertFalse(state.rejected)
        self.assertFalse(index.floor_known_barriers)

    def test_route_rejection_continues_to_the_next_station_and_keeps_cluster_identity(self):
        m = self.mapping(); index = m.frontier_index; cache = index.observer_cache
        allowed = {index.task_id(key) for key in index.by_column[(0, 0)]}
        excluded = set(index.physical_tasks()[0])-allowed
        data = candidates([(.8, 0., 0.), (.8, .2, 0.), (1.2, 0., 0.)])
        def admit(body, *args, **kwargs):
            return dict(views={body: dict(gain=1, yaw=0.)}, rays={}, unknown_blockers=[])
        limits = (admit, lambda *args: (.5, 1., 1), .15, 2., 4., .2)
        with patch.object(cache, 'candidates', return_value=data), patch.object(
                index.observation_model, '_visibility_view', return_value=dict(gain=1)):
            options = dict(base=(0., -1., 0.), floor=(0., .08), floor_selection=limits,
                           query_budget=2., excluded_clusters=excluded)
            first = next(row for row in index.query(**options)['clusters'] if row.get('band_search'))
            self.assertEqual(first['observations'][0], [.8, 0., 0.])
            self.assertTrue(index.reject_floor_view(first['id'], (.8, 0., 0.), False, []))
            second = next(row for row in index.query(**options)['clusters'] if row.get('band_search'))
        self.assertEqual(first['id'], second['id'])
        self.assertEqual(second['observations'][0], [.8, .2, 0.])
        self.assertNotIn([.8, 0., 0.], second['observations'])
        self.assertFalse(index.floor_known_barriers)

    def batch_fixture(self, points, admit, deadline=None):
        m=self.mapping();index=m.frontier_index;cache=index.observer_cache
        key=next(k for k in index.by_column[(0,0)] if index.nodes[k].height==0.)
        state=FloorViewSearch(1,(),{key:index.nodes[key]},band_search=True)
        with patch.object(cache,'candidates',return_value=candidates(points)),patch.object(
                index.observation_model,'_visibility_view',return_value=dict(gain=1)):
            result=cache.select({key},base=(0.,-1.,0.),floor=(0.,.08),direction_search=state,
                deadline=deadline,admission=(admit,lambda *args:(.5,1.,1),.15,True))
        return result,state,cache

    def test_default_batch_is_three_and_stops_without_testing_farther_points(self):
        self.assertEqual(MapSettings().floor_band_view_batch,3)
        tested=[]
        def admit(body,*args,**kwargs):
            tested.append(tuple(body[:2]))
            return dict(views={body:dict(gain=1,yaw=0.)},rays={},unknown_blockers=[])
        result,_,_=self.batch_fixture([(.8,0.,0.),(.8,.2,0.),(1.2,0.,0.),(1.2,.2,0.)],admit)
        self.assertEqual(len(result),3)
        self.assertEqual(len(tested),3)

    def test_one_or_two_views_are_returned_without_filling_batch(self):
        for count in (1,2):
            def admit(body,*args,**kwargs):
                return dict(views={body:dict(gain=1,yaw=0.)},rays={},unknown_blockers=[])
            result,_,_=self.batch_fixture([(.8,0.,0.),(.8,.2,0.)][:count],admit)
            self.assertEqual(len(result),count)

    def test_deadline_returns_one_certified_view_and_keeps_search_progress(self):
        now=[10.];tested=[]
        def admit(body,*args,**kwargs):
            tested.append(tuple(body[:2]));now[0]=12.
            return dict(views={body:dict(gain=1,yaw=0.)},rays={},unknown_blockers=[])
        with patch('legbot_exploration.pct_frontier_observers.time.monotonic',side_effect=lambda:now[0]):
            result,state,cache=self.batch_fixture([(.8,0.,0.),(1.2,0.,0.)],admit,deadline=11.)
        self.assertEqual(result,[[.8,0.,0.]])
        self.assertTrue(cache.pending)
        self.assertEqual(len(state.direction_results),1)
        self.assertEqual(len(tested),1)

    def test_pending_better_rank_is_not_hidden_by_a_cached_farther_view(self):
        m=self.mapping();index=m.frontier_index;cache=index.observer_cache
        farther=(1.2,0.,0.);better=(.8,0.,0.)
        state=FloorViewSearch(1,(),{},band_search=True)
        state.band_scores={farther:(0,1.2),better:(0,.8)}
        now=[10.]
        def admit(body,*args,**kwargs):
            now[0]=12.
            return dict(views={body:dict(gain=1,yaw=0.)},rays={},unknown_blockers=[])
        with patch('legbot_exploration.pct_frontier_observers.time.monotonic',side_effect=lambda:now[0]):
            result=cache._safe_views([farther,better],{farther:1.2,better:.8},np.array([[0.,0.,0.]]),[],
                dict(scores={farther:1,better:1}),
                (admit,lambda *args:(.5,1.,1),.15,True),set(),1,11.,None,10.,lambda p:p,None,True,state)
        self.assertEqual(result,[])
        self.assertTrue(cache.pending)
        self.assertIn(farther,state.direction_results)

    def test_changed_local_geometry_reopens_a_cached_occluded_station(self):
        m = self.mapping(); index = m.frontier_index; cache = index.observer_cache
        key = next(k for k in index.by_column[(0, 0)] if index.nodes[k].height == 0.)
        members = {key}; state = FloorViewSearch(1, (), {key: index.nodes[key]}, band_search=True)
        revision = 1
        tested = []
        def admit(body, *args, **kwargs):
            tested.append(revision)
            if revision == 1:
                return dict(views={}, rays={}, unknown_blockers=[], rejections={'lidar_occluded': 1})
            return dict(views={body: dict(gain=1, yaw=0.)}, rays={}, unknown_blockers=[])
        with patch.object(cache, 'candidates', return_value=candidates([(.8, 0., 0.)])), patch.object(
                index.observation_model, '_visibility_view', return_value=dict(gain=1)):
            args = dict(base=(0., -1., 0.), floor=(0., .08), direction_search=state,
                        admission=(admit, lambda *args: (.5, 1., revision), .15, True))
            self.assertEqual(cache.select(members, **args), [])
            revision = 2
            self.assertEqual(cache.select(members, **args), [[.8, 0., 0.]])
        self.assertEqual(tested, [1, 2])
        self.assertNotIn((.8, 0., 0.), state.occluded_poses)


if __name__ == '__main__':
    unittest.main()
