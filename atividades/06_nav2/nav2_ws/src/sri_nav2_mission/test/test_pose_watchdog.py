"""Exercita o tick de produção sem importar ROS, usando só a função extraída por AST."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest

SOURCE = Path(__file__).resolve().parents[1]/'sri_nav2_mission/mission_node.py'
tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
mission = next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Mission')
tick = next(n for n in mission.body if isinstance(n,ast.FunctionDef) and n.name=='tick')
space = {'time':SimpleNamespace(monotonic=lambda:50.0)}
exec(compile(ast.Module(body=[tick],type_ignores=[]),str(SOURCE),'exec'),space)


class PoseWatchdogTest(unittest.TestCase):
    def state(self, active):
        actions=[]
        node=SimpleNamespace(finished=False,gate=SimpleNamespace(active=active),
            cfg={'startup_timeout_wall_s':120,'goal_timeout_wall_s':180,'pose_max_age_wall_s':1},
            results=[],started=0,pose=[1,1,0],pose_received=35,last_initial=49,
            nav_active=True,state_future=None,state_client=SimpleNamespace(service_is_ready=lambda:False),
            client=SimpleNamespace(server_is_ready=lambda:True),goal_started=10,
            send_next=lambda:actions.append('send'),fail=lambda why:actions.append(why),publish_initial=lambda:None)
        return node,actions

    def test_stale_pose_before_first_goal_does_not_dispatch(self):
        node,actions=self.state(None)
        space['tick'](node)
        self.assertNotIn('send',actions)

    def test_stale_pose_during_active_goal_halts(self):
        node,actions=self.state(0)
        space['tick'](node)
        self.assertIn('pose_stale',actions)
        self.assertNotIn('send',actions)

    def test_fresh_pose_allows_first_dispatch(self):
        node,actions=self.state(None)
        node.pose_received=49.9
        space['tick'](node)
        self.assertEqual(actions,['send'])


if __name__=='__main__':
    unittest.main()
