#!/usr/bin/env python3
"""Enrich derived summaries only; never rewrite raw scans, points or trajectories."""
import csv
import json
import math
from pathlib import Path
import statistics
from summarize_mapping import quantile, surface_distance

ROOT=Path(__file__).resolve().parents[1]

def main():
    out=ROOT/'resultados'
    summary=json.loads((out/'summary.json').read_text())
    origin=json.loads((out/'odom_origin.json').read_text())
    geometry=json.loads((out/'geometry.json').read_text())
    x0,y0=origin['truth_world_position'][:2];a0=origin['truth_world_yaw'];c,s=math.cos(a0),math.sin(a0)
    errors=[]
    with (out/'points_odom.csv').open() as handle:
        for row in csv.DictReader(handle):
            x,y=float(row['x_lidar'])-.03,float(row['y_lidar'])
            wx,wy=x0+c*x-s*y,y0+s*x+c*y
            errors.append(surface_distance(wx,wy,geometry['obstacles']))
    stats={'median_m':statistics.median(errors),'mean_m':statistics.mean(errors),'rmse_m':math.sqrt(statistics.mean(v*v for v in errors)),'p95_m':quantile(errors,.95),'max_m':max(errors)}
    summary['metrics']['surface_residuals']['sensor_anchored_initial']=stats
    summary['counterexample_definitions']={
        'untransformed_local':'Raw (x_lidar,y_lidar) placed at odom origin; neither fixed sensor extrinsic nor robot motion applied. Retained only as an additional didactic reference.',
        'sensor_anchored_initial':'(x_lidar-0.03,y_lidar), applying fixed base-to-lidar extrinsic and leaving the base at its initial pose for every scan. This is the counterexample used in the comparison figure and independent audit.',
        'odom':'Exact per-scan TF from encoder odometry composed with fixed base-to-lidar extrinsic.',
        'truth':'Observed full 3D pose transforms each scan only for evaluation; initial world XY/yaw alignment shared with odom. Never used to estimate the map.'}
    diagnostic=json.loads((out/'outlier_diagnostics.json').read_text())
    summary['surface_outliers']={k:diagnostic[k] for k in ['point_count','count_residual_gt_0p05m','count_residual_gt_0p10m','count_residual_gt_0p20m']}
    summary['surface_outliers']['interpretation']='Outliers remain in the map. Largest residuals occur near native range discontinuities and also persist in truth projection; rendering/edge effects are plausible, but a causal explanation was not proven.'
    verification=json.loads((out/'artifact_verification.json').read_text())
    summary['scan_capture_windows']=verification['scan_capture_windows']
    summary['scan_capture_window_explanation']='Controller captures 0.1 through 36.0 s; producer and mapper continue through 36.3 s while stopping and draining callbacks. The controller 360 scans exactly match the mapper prefix; no acquisition is missing from the map.'
    summary['limits']=[value for value in summary['limits'] if not value.startswith('Native logs have1818steps')]
    summary['limits'].extend([
        'Native logs have 1818 steps from 0.02 s; ROS topic subscriptions start at 0.08 s for clock/odom/TF due initial discovery. Every scan from 0.1 s has its exact-time clock, odom and TF captured.',
        'Zero configured sensor noise does not imply zero rendering, sampling or depth discontinuity artifacts; all finite in-range outliers remain included.',
        'Covariances in published Odometry are unestimated zero placeholders, not quantified perfect certainty.'
    ])
    summary['limits']=list(dict.fromkeys(summary['limits']))
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    (out/'surface_residuals.json').write_text(json.dumps(summary['metrics']['surface_residuals'],indent=2,allow_nan=False)+'\n')
    (out/'provenance_checks.json').write_text(json.dumps(verification,indent=2)+'\n')
    print(json.dumps({'sensor_anchored_initial':stats,'scan_windows':summary['scan_capture_windows'],'source_data_changed':False},indent=2))

if __name__=='__main__':main()
