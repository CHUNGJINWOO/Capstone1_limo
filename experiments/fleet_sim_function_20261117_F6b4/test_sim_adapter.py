import copy, threading, unittest
from sim_adapter import only_followpath, pending_followpath, functional_robot_class

class FunctionalAssumptionTests(unittest.TestCase):
    def setUp(self):
        self.p, self.c = 'a'*32, 'b'*32
        self.g = {'source':'SIM_ONLY_GATE_R7', 'active_goal_uuids':[self.p,self.c], 'foreign_active_goal_uuids':[self.c], 'gate_nav_evidence':{'active_uuids':[self.p,self.c], 'servers':{'navigate_to_pose':{'verdict':'ACTIVE_GOALS','active_uuids':[self.p]}, 'follow_path':{'verdict':'ACTIVE_GOALS','active_uuids':[self.c]}, 'spin':{'verdict':'IDLE_PROVEN_EL','active_uuids':[]}}}}
    def test_parent_and_followpath(self): self.assertTrue(only_followpath(self.g,self.p))
    def test_unowned_parent_rejected(self): self.assertFalse(only_followpath(self.g,'c'*32))
    def test_other_action_rejected(self):
        self.g['gate_nav_evidence']['servers']['spin']={'verdict':'ACTIVE_GOALS','active_uuids':['c'*32]}
        self.assertFalse(only_followpath(self.g,self.p))
    def test_unknown_other_action_rejected(self):
        self.g['gate_nav_evidence']['servers']['spin']['verdict']='UNOBSERVED'
        self.assertFalse(only_followpath(self.g,self.p))
    def test_unknown_goal_rejected(self):
        self.g['gate_nav_evidence']['active_uuids'].append('c'*32)
        self.g['active_goal_uuids'].append('c'*32)
        self.assertFalse(only_followpath(self.g,self.p))
    def test_missing_followpath_rejected(self):
        self.g['gate_nav_evidence']['servers']['follow_path']['active_uuids']=[]
        self.assertFalse(only_followpath(self.g,self.p))
    def test_requires_goal_handle(self):
        class Fake:
            def __init__(self, goal):
                self.lock=threading.RLock(); self.goal=goal; self.active={'goal_uuid':'a'*32,'handle':None}
            def _nav2_goals(self): return self.goal
        robot=functional_robot_class(Fake)(copy.deepcopy(self.g))
        self.assertEqual(robot._nav2_goals()['foreign_active_goal_uuids'],[self.c])
        robot.active['handle']=object()
        self.assertEqual(robot._nav2_goals()['foreign_active_goal_uuids'],[])
        robot.active['cancel_requested']=True
        self.assertEqual(robot._nav2_goals()['foreign_active_goal_uuids'],[self.c])
    def test_no_mutation(self):
        before=copy.deepcopy(self.g); only_followpath(self.g,self.p); self.assertEqual(before,self.g)
    def test_pending_parent_only_accepted(self): self.assertTrue(pending_followpath({'active_goal_uuids':[self.p]},self.p))
    def test_unobserved_server_not_assumed(self):
        self.g['gate_nav_evidence']['servers']['navigate_to_pose']['verdict']='UNOBSERVED'
        self.assertFalse(only_followpath(self.g,self.p))

if __name__ == '__main__': unittest.main(verbosity=2)
