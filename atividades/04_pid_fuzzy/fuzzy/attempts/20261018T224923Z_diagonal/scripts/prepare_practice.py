"""Derive the new Fuzzy practice without modifying PID sources or experiments."""
from pathlib import Path
import hashlib,json
ROOT=Path(__file__).resolve().parents[1];OLD=ROOT.parent/'pid_turtlebot3_2026-10-18'
if (ROOT/'scripts/fuzzy_controller.py').exists():
    raise RuntimeError('One-time bootstrap already completed. Preserve the corrected Fuzzy sources and use run_fuzzy.py; do not regenerate them from PID.')
sources={}
for original,new in [('pid_controller.py','fuzzy_controller.py'),('pid_odom_driver.py','fuzzy_odom_driver.py'),('run_pid.py','run_fuzzy.py')]:
    path=OLD/'scripts'/original;text=path.read_text();sources[original]={'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
    if original=='pid_controller.py':
        begin=text.index('class PID:');end=text.index('class Controller(Node):')
        text=text[:begin]+'from fuzzy_engine import FuzzySystem\n\n'+text[end:]
        text=text.replace("self.linear=PID(self.cfg['pid_linear']);self.angular=PID(self.cfg['pid_angular'],True)","self.linear=FuzzySystem(self.cfg['fuzzy_linear']);self.angular=FuzzySystem(self.cfg['fuzzy_angular'])")
    if original=='run_pid.py':
        begin=text.index('BASE=');end=text.index('\ndef digest',begin)
        oldbase=text[begin:end];cut=oldbase.index("      'pid_linear'")
        text=text[:begin]+oldbase[:cut]+"      'fuzzy_linear':LINEAR, 'fuzzy_angular':ANGULAR}"+text[end:]
        text=text.replace('ROOT=Path(__file__)', 'from fuzzy_engine import LINEAR,ANGULAR\nROOT=Path(__file__)')
        text=text.replace("'short_timeout':{'target_odom_xy':[3.,0.],'expected_terminal':'TIMEOUT','sim_timeout_s':2.0}}", "'short_timeout':{'target_odom_xy':[3.,0.],'expected_terminal':'TIMEOUT','sim_timeout_s':2.0},\n    'nan_input':{'target_odom_xy':[1.2,0.],'expected_terminal':'INVALID_ODOM','inject_nan_after_sim_s':3.0,'comparison_role':'separate safety regression, not a PID comparison'}}")
        text=text.replace("ROS_DOMAIN_ID='199'","ROS_DOMAIN_ID='200'").replace('14919','14920').replace('fixed_gains_across_scenarios','fixed_memberships_and_rules_across_scenarios')
    text=text.replace('pid_controller','fuzzy_controller').replace('pid_odom_driver','fuzzy_odom_driver').replace('run_pid','run_fuzzy').replace('/mestrado_pid/','/mestrado_fuzzy/').replace('MESTRADO_PID_RUN','MESTRADO_FUZZY_RUN').replace('pid_steps.jsonl','fuzzy_steps.jsonl').replace('pid_new_odom','fuzzy_new_odom').replace('position_pid','position_fuzzy').replace('Burger PID','Burger Fuzzy').replace('PID position control','Fuzzy position control')
    (ROOT/'scripts'/new).write_text(text)
(ROOT/'assets/derivation.json').write_text(json.dumps({'sources':sources,'changes':['New Mamdani inference in both channels','New ROS namespace/domain/port','Same robot physics, encoders, goals and arrival criteria','Strict JSON nonfinite serialization and explicit invalid-input stop implemented in new controller only']},indent=2)+'\n')
