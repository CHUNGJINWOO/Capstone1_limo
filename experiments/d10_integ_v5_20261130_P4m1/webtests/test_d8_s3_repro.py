"""[D8 S3] V3e 재현 근거: 정지가 확인되기 전의 재개·시작 요청을 **서버가 명령으로 만들면 안 된다**. V3e에 있는 인터페이스만 쓴다.

수정 전 V3e에서는 Gap 시험이 AssertionError로 실패해야 하고 Control은 통과한다. 게이트 직접 경로는 다루지 않는다(게이트 쪽은 S2).
"""
import unittest

import test_d5_v2_mapping_chain as chain


class Repro(chain.Chain):
    def ops_of(self, name):
        return [r for r in self.rows('commands', "type='distributed_op'") if '"%s"' % name in r['payload_json']]

    def pause_requested(self):
        self.operate('arm'); self.operate('mapping_start')
        self.still = False
        self.operate('mapping_pause')
        self.assertEqual(self.mapping(), 'PAUSE_REQUESTED')


class Gap(Repro):
    def test_resume_before_stationary_evidence_must_not_create_a_command(self):
        self.pause_requested()
        self.op('mapping_resume')
        self.assertEqual(self.ops_of('mapping_resume'), [])

    def test_start_before_stationary_evidence_must_not_create_a_command(self):
        self.pause_requested()
        before = len(self.ops_of('mapping_start'))
        self.op('mapping_start')
        self.assertEqual(len(self.ops_of('mapping_start')), before)


    def test_resume_queued_before_a_stop_must_not_be_delivered(self):
        self.pause_requested()
        self.still = True; self.step(7)
        self.assertEqual(self.mapping(), 'PAUSED')
        status, resume = self.op('mapping_resume')
        self.assertEqual(status, 202, resume)
        self.assertEqual(self.op('mapping_stop')[0], 202)
        delivered = [c['command_id'] for c in self.report()['commands']]
        self.assertNotIn(resume['command_id'], delivered)


class Control(Repro):
    def test_resume_after_confirmed_pause_runs_again(self):
        self.pause_requested()
        self.still = True; self.step(7)
        self.assertEqual(self.mapping(), 'PAUSED')
        self.assertEqual(self.operate('mapping_resume')[1]['status'], 'SUCCEEDED')

    def test_stop_is_accepted_while_pause_is_unconfirmed(self):
        self.pause_requested()
        self.assertEqual(self.op('mapping_stop')[0], 202)


if __name__ == '__main__':
    unittest.main(verbosity=2)
