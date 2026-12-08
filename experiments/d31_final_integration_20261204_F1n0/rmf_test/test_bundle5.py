import json
import os
from pathlib import Path
import tempfile
import unittest
from urllib.request import Request, urlopen

from fixture import Fixture, ROBOT
from limo_rmf_adapter.mission_client import MissionApiError
from limo_rmf_adapter.onboard_client import OnboardMissionClient, confirmed_pose
from limo_rmf_adapter.runner import MissionRunner

GOAL = {'frame_id':'map','x':0.5,'y':0.25,'yaw_rad':.2}


class Result:
    def __init__(self):
        self.done_events = []
    def progress(self, *_):
        pass
    def done(self, _, ok, reason):
        self.done_events.append((ok,reason))


class Bundle5(unittest.TestCase):
    def setUp(self):
        d=tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.f=Fixture(d.name)
        self.addCleanup(self.f.close)
        self.mv=self.f.maps[0]
        self.client=OnboardMissionClient(self.f.url,str(self.f.rmf_token),self.mv['map_version_id'],self.mv['bundle_sha256'],
                                         test_admission_fence=os.environ.get('FENCED_CANDIDATE')=='1')

    def rejected(self, code, fn, *args):
        with self.assertRaises(MissionApiError) as exc:
            fn(*args)
        self.assertEqual(exc.exception.code,code,str(exc.exception))

    def test_status_and_map_readiness(self):
        f=self.f
        epoch=f.load(f.rmf,ready=False)
        self.rejected('rmf_map_or_pose_unconfirmed',self.client.ready,ROBOT,'rmf-demo',epoch)
        f.state='CONFIRMED'; f.post()
        self.rejected('rmf_nav2_not_ready',self.client.ready,ROBOT,'rmf-demo',epoch)
        f.ready=True; f.post()
        self.client.ready(ROBOT,'rmf-demo',epoch)
        robot=self.client.get_robot(ROBOT)
        self.assertEqual(confirmed_pose(robot,self.mv['map_version_id']),tuple(f.location))
        self.assertEqual(robot['state']['battery']['percent'],72)
        self.rejected('lease_required',self.client.ready,ROBOT,'rmf-demo',epoch+1)
        self.rejected('rmf_goal_check_refused',self.client.create_bound_mission,ROBOT,dict(GOAL,x=3.),'outside','',
                      'rmf-demo',epoch)
        f.load(f.rmf,1)
        self.rejected('rmf_map_or_pose_unconfirmed',self.client.ready,ROBOT,'rmf-demo',epoch)
        f.load(f.rmf,2)
        self.rejected('rmf_map_or_pose_unconfirmed',self.client.ready,ROBOT,'rmf-demo',epoch)
        self.rejected('safety_not_ready',f.rmf._req,'POST','/missions',dict(robot_id=ROBOT,goal=GOAL,
                      idempotency_key='unverified-default',lease_epoch=epoch))
        self.assertEqual(f.rmf.list_missions(ROBOT),[])

    def test_arrival_cancel_failure_and_exclusive_lease(self):
        f=self.f
        epoch=f.load(f.rmf)
        runner=MissionRunner(self.client,ROBOT,str(f.root/'runner.json'),log=lambda _:None)
        self.addCleanup(runner.close)
        runner._tick()
        self.assertEqual(runner.lease_epoch,epoch)
        self.rejected('lock_held',f.web.lease,ROBOT,'acquire',60)
        self.rejected('lease_required',f.web._req,'POST',f'/robots/{ROBOT}/manual-bench',
                      {'action':'start','epoch':epoch})

        self.rejected('lease_required',f.web._req,'POST','/missions',dict(robot_id=ROBOT,goal=GOAL,
                      idempotency_key='foreign',lease_epoch=epoch))
        for outcome in ('SUCCEEDED','FAILED','CANCELED'):
            cb=Result()
            runner.follow_path([(GOAL['x'],GOAL['y'],GOAL['yaw_rad'])],cb)
            runner._tick()
            active=runner.snapshot()['active']
            self.assertIsNotNone(active)
            nav=next(c for c in f.post() if c['type']=='navigate_to_pose')
            ctx=nav['payload']['safety_context']
            self.assertEqual((ctx['map_version_id'],ctx['lease_owner'],ctx['lease_epoch']),
                             (self.mv['map_version_id'],'rmf-demo',epoch))
            f.ack(nav,'EXECUTING')
            f.active={'mission_id':nav['mission_id'],'command_id':nav['command_id'],'goal_handle_available':True}
            f.post()
            runner._tick()
            self.assertEqual(runner.snapshot()['active']['status'],'EXECUTING')
            if outcome=='CANCELED':
                runner.stop(); runner._tick()
                self.assertEqual(f.rmf.get_mission(active['mission_id'])['status'],'CANCELING')
                cancel=next(c for c in f.post() if c['type']=='cancel_mission')
                f.ack(cancel,'SUCCEEDED')
            f.ack(nav,outcome)
            f.active=None
            f.post()
            runner._tick()
            self.assertEqual(f.rmf.get_mission(active['mission_id'])['status'],outcome)
            self.assertIsNone(runner.snapshot()['active'])
            if outcome!='CANCELED':
                self.assertEqual(cb.done_events[0][0],outcome=='SUCCEEDED')
        runner.close()
        f.load(f.web)
        self.rejected('lock_held',f.rmf.lease,ROBOT,'acquire',60)

    def test_records_map_switch_race_in_existing_contract(self):
        """Reproduce the admission gap with two synthetic verified versions and one principal."""
        f=self.f
        epoch=f.load(f.rmf)
        class RacingClient(OnboardMissionClient):
            def _req(client, method, path, body=None):
                if method=='POST' and path=='/missions':
                    f.load(f.rmf,1)
                return super()._req(method,path,body)
        fenced=os.environ.get('FENCED_CANDIDATE')=='1'
        race=RacingClient(f.url,str(f.rmf_token),self.mv['map_version_id'],self.mv['bundle_sha256'],
                          test_admission_fence=fenced)
        if fenced:
            self.rejected('map_version_mismatch',race.create_bound_mission,
                          ROBOT,GOAL,'race-fixture','','rmf-demo',epoch)
            self.assertEqual(f.rmf.list_missions(ROBOT),[])
            return
        view, created=race.create_bound_mission(ROBOT,GOAL,'race-fixture','','rmf-demo',epoch)
        self.assertTrue(created)
        record=f.db.one('SELECT v FROM meta WHERE k=?', ('admission:'+view['mission_id'],))
        result=json.loads(record['v'])
        self.assertEqual(result['context']['map_version_id'],f.maps[1]['map_version_id'])
        self.assertNotEqual(result['context']['map_version_id'],self.mv['map_version_id'])

    def test_visitor(self):
        f=self.f
        f.load(f.web)
        f.web._req('POST','/guide/service',dict(robot_id=ROBOT,enabled=True))
        dest=f.web._req('POST','/guide/destinations',dict(name='Synthetic room',map_version_id=self.mv['map_version_id'],
                              x=GOAL['x'],y=GOAL['y']))[1]
        token=f.admin._req('POST','/visitor-links',{})[1]['token']
        headers={'Authorization':'Visitor '+token,'X-Visitor-Session':'synthetic012345678','Content-Type':'application/json'}
        def visitor(path, data=None):
            req=Request(f.url+'/api/v1/visitor'+path,headers=headers,
                        data=json.dumps(data).encode() if data is not None else None)
            with urlopen(req,timeout=4) as rsp:
                return json.load(rsp)
        target=dest.get('destination',dest)['destination_id']
        # [d31 통합 사본] 방문자 공개는 기본 거부다(d30). 먼저 비공개 층 요청이 404 이고 임무가 없음을 확인한 뒤, 이 합성 층만 공개로 본다.
        from urllib.error import HTTPError
        with self.assertRaises(HTTPError) as denied:
            visitor('/requests',{'destination_id':target})
        self.assertEqual(denied.exception.code,404)
        self.assertEqual(f.rmf.list_missions(ROBOT),[])
        f.fleet.visitor_floor_gate=lambda floor_id: True
        r=visitor('/requests',{'destination_id':target})
        if os.environ.get('VISITOR_CANDIDATE') != '1':
            self.assertEqual((r['status'],r['reason']),('UNAVAILABLE','ROBOT_NOT_READY'))
            self.assertEqual(f.rmf.list_missions(ROBOT),[])
            return
        self.assertEqual(r['status'],'ACCEPTED')
        mission=f.rmf.list_missions(ROBOT)[0]
        self.assertEqual(mission['created_by'],'operator')
        cmd=next(c for c in f.post() if c['type']=='navigate_to_pose')
        f.ack(cmd,'FAILED')
        f.fleet.guide_tick()
        self.assertEqual(visitor('/requests/'+r['request_id'])['status'],'FAILED')
        f.ready=False; f.post()
        r=visitor('/requests',{'destination_id':target})
        self.assertEqual((r['status'],r['reason']),('UNAVAILABLE','ROBOT_NOT_READY'))


if __name__=='__main__':
    unittest.main()
