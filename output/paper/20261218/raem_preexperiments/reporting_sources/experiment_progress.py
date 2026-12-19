"""Common experiment failure window; observes measurements, never drives robots."""
import math


class ExperimentProgress:
    def __init__(self, timeout_sim_s=120., minimum_distance_m=.2,
                 minimum_ground_coverage_gain=.001, minimum_3d_coverage_gain=.001):
        values=(timeout_sim_s,minimum_distance_m,minimum_ground_coverage_gain,minimum_3d_coverage_gain)
        if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or v<=0 for v in values):
            raise ValueError('Experiment progress thresholds must be finite and positive')
        self.timeout,self.distance,self.ground_gain,self.voxel_gain=map(float,values)
        self.checkpoint=None;self.last=None;self.expired=False

    def observe(self, sim, distance, ground, voxel, phase):
        values=(sim,distance,ground,voxel)
        if any(not math.isfinite(v) for v in values):raise ValueError('Nonfinite progress measurement')
        if self.last is not None and sim<self.last['sim_s']:
            raise ValueError('Simulation clock reversed in experiment progress monitor')
        now=dict(sim_s=sim,xy_path_m=distance,ground_coverage=ground,voxel_coverage=voxel,phase=phase)
        previous=self.checkpoint
        if (previous is None or phase!=previous['phase'] or distance-previous['xy_path_m']>=self.distance-1e-12
                or ground-previous['ground_coverage']>=self.ground_gain-1e-12
                or voxel-previous['voxel_coverage']>=self.voxel_gain-1e-12):
            self.checkpoint=now
        self.last=now
        self.expired=sim-self.checkpoint['sim_s']>=self.timeout-1e-9
        return self.expired

    def summary(self):
        return dict(policy='common_experiment_failure_only_no_navigation_control',
            timeout_sim_s=self.timeout,minimum_distance_m=self.distance,
            minimum_ground_coverage_gain=self.ground_gain,minimum_3d_coverage_gain=self.voxel_gain,
            checkpoint=self.checkpoint,last=self.last,expired=self.expired,
            no_progress_sim_s=None if self.last is None else self.last['sim_s']-self.checkpoint['sim_s'])
