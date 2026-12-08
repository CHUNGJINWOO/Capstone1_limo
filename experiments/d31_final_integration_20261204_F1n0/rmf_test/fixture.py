"""Temporary HTTP fixture for real bundle5 code. The Agent and physical feedback are synthetic."""

import hashlib
import json
from pathlib import Path
import secrets
import threading
import time
from types import SimpleNamespace

from fleet_server.auth import Auth, init_tokens
from fleet_server.db import DB
from fleet_server.http_api import Servers
from fleet_server.map_registry import MapRegistry
from fleet_server.service import Fleet
from limo_rmf_adapter.mission_client import MissionClient

ROBOT = 'demo'
BOOT = 'synthetic-boot-1'
PROFILE = dict(mode='real', simulated=False, protocol_version=2, safety_contract_version=1,
               boot_id=BOOT, navigation_profile='onboard_nav', navigation_localization=True,
               missions_enabled=True, mapping_worker=False)
YAML = b'image: map.pgm\nmode: trinary\nresolution: .05\norigin: [-2., -2., 0.]\nnegate: 0\noccupied_thresh: .65\nfree_thresh: .196\n'


class Fixture:
    def __init__(self, folder):
        self.root = Path(folder)
        self.sec = self.root / 'secret'
        init_tokens(str(self.root), str(self.sec), [ROBOT])
        file = self.root / 'auth.json'
        d = json.loads(file.read_text())
        secret = secrets.token_urlsafe(28)
        d['tokens'].append(dict(name='rmf-demo',role='operator',robot_id=None,
                                sha256=hashlib.sha256(secret.encode()).hexdigest()))
        file.write_text(json.dumps(d))
        self.rmf_token = self.sec / 'rmf.token'
        self.rmf_token.touch(mode=0o600)
        self.rmf_token.write_text(secret)
        self.reg = MapRegistry(str(self.root/'map_registry.db'),str(self.root/'map_store'))
        self.reg.create_facility('test','Synthetic')
        self.reg.create_building('demo','test','Synthetic Building')
        self.reg.create_floor('f1','demo','L1')
        self.maps = [self.map_map('sim_a',80,True), self.map_map('sim_b',81,True), self.map_map('sim_unverified',82,False)]
        self.db = DB(str(self.root/'fleet.db'))
        cfg = SimpleNamespace(offline_after_s=6,command_ttl_s=45,resend_after_s=.1,
                              onboard_navigation=True,onboard_nav_unverified=False)
        self.fleet = Fleet(self.db,cfg)
        self.srv = Servers(self.fleet,Auth(str(self.root)),['127.0.0.1'],0,map_registry=self.reg)
        self.thread = threading.Thread(target=self.srv.serve_forever,daemon=True)
        self.thread.start()
        self.url = 'http://127.0.0.1:' + str(self.srv.srvs[0].server_address[1])
        self.agent = MissionClient(self.url,str(self.sec/f'agent-{ROBOT}.token'))
        self.web = MissionClient(self.url,str(self.sec/'operator.token'))
        self.admin = MissionClient(self.url,str(self.sec/'admin.token'))
        self.rmf = MissionClient(self.url,str(self.rmf_token))
        self.seq = 0
        self.location = [-1.15, 0., .45]
        self.nav = None
        self.state = 'WAIT_INITIAL_POSE'
        self.ready = False
        self.active = None
        self.agent._req('POST','/agent/hello',{'robot_id':ROBOT,'agent':PROFILE})
        self.agent._req('POST','/agent/reconcile',{'robot_id':ROBOT,'agent_boot_id':BOOT,
                         'journal':{},'execution':{'active':None,'pending_cancel_ids':[]},'journal_ok':True})

    def map_map(self, label,w,verified):
        pgm = f'P5\n{w} 80\n255\n'.encode()+bytes([254])*(w*80)
        mv = self.reg.register_map_bundle(floor_id='f1',label=label,yaml_bytes=YAML,pgm_bytes=pgm)['map_version']
        if verified:
            self.reg.verify_map_version(mv['map_version_id'],status='VERIFIED',
                                        evidence={'method':'synthetic'},actor='test')
        return self.reg.get_map_version(mv['map_version_id'])

    def load(self, actor, map_index=0, ready=True):
        lease = actor.lease(ROBOT,'acquire',60)
        common = {'epoch':lease['epoch']}
        mv = self.maps[map_index]
        path = f'/robots/{ROBOT}/navigation'
        actor._req('POST',path,dict(common,action='LOAD',map_version_id=mv['map_version_id'],
                                   expected_content_sha256=mv['sha256']['content_sha256']))
        self.nav = actor._req('POST',path,dict(common,action='INITIAL_POSE',
                                              x=self.location[0],y=self.location[1],yaw=self.location[2]))[1]['request']
        self.state = 'CONFIRMED' if ready else 'WAIT_INITIAL_POSE'
        self.ready = ready
        self.post()
        return lease['epoch']

    def post(self):
        nav = self.nav or {}
        loc = dict(status=self.state,request_id=nav.get('request_id'),
                   map_version_id=nav.get('map_version_id'),
                   initial_pose_seq=(nav.get('initial_pose') or {}).get('seq'))
        x,y,yaw = self.location
        state = dict(schema_version=1, localization=loc, localization_status=self.state,
                     localization_map_version_id=loc['map_version_id'], map_version_id=loc['map_version_id'],
                     map_verified=nav.get('map_verified'),
                     pose=dict(status='OK',frame_id='map',x=x,y=y,yaw_rad=yaw,age_s=0.),
                     battery={'percent':72}, operation_mode='NAVIGATION',
                     nav2=dict(status='ACTIVE_GOAL' if self.active else 'READY' if self.ready else 'UNAVAILABLE',
                               action_server_ready=self.ready, action='navigate_to_pose'),
                     execution=dict(active=self.active,pending_cancel_ids=[],
                                    nav2_goals=dict(known=True,active_count=int(self.active is not None))),
                     lidar={'status':'OK','age_s':0.},
                     onboard=dict(motor={'output':'LOCKED','problem':None},
                                  safety={'state':'NORMAL','latched':False,'age_s':0.,'motor_output':'LOCKED'},
                                  safety_epoch=1,safety_boot='synthetic-safety'))
        self.seq += 1
        return self.agent._req('POST','/agent/state',{'robot_id':ROBOT,'agent_boot_id':BOOT,
                              'seq':self.seq,'state':state})[1].get('commands',[])

    def ack(self, command, status, reason='synthetic'):
        return self.agent._req('POST','/agent/commands/'+command['command_id']+'/ack',
                               {'robot_id':ROBOT,'agent_boot_id':BOOT,'status':status,'detail':reason})

    def close(self):
        self.srv.stop_evt.set()
        self.thread.join(5)
        self.reg.close()
        self.db.c.close()
