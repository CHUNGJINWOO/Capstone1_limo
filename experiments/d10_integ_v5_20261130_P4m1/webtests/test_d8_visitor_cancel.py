"""[D8] 방문자 취소: 전달하지 않은 취소를 '취소 중'·'취소됨'으로 표시하지 않는다. 모의 Central, 임시 DB. 소켓·ROS 없음."""
import unittest

import test_d5_v2_guide as guide
from fleet_server.service import ApiError


class VisitorCancel(guide.Guide):
    def request_id(self):
        self.open_service()
        status, body = self.ask()
        self.assertEqual((status, body['status']), (201, 'ACCEPTED'), body)
        self.report()
        return body['request_id']

    def cancel(self, rq):
        return self.visitor('POST', f'requests/{rq}/cancel', {})

    def status(self, rq):
        return self.rows('guide_requests', "request_id='%s'" % rq)[0]['status']

    def test_control_forwarded_cancel_is_pending(self):
        rq = self.request_id(); self.cancel(rq)
        self.assertEqual((self.status(rq), len(self.rows('commands', "type='cancel_mission'"))), ('CANCELING', 1))

    def test_refused_cancel_is_not_shown_as_canceling(self):
        rq = self.request_id()

        def refuse(*a, **k):
            raise ApiError(409, 'cancel_refused', 'unit')
        self.f.cancel_mission = refuse
        self.cancel(rq)
        self.assertNotIn(self.status(rq), ('CANCELING', 'CANCELED'))

    def test_unforwarded_cancel_is_not_shown_as_canceled(self):
        rq = self.request_id()
        self.f.db.x("UPDATE missions SET idempotency_key='other'")
        self.cancel(rq)
        self.assertEqual((self.status(rq), len(self.rows('commands', "type='cancel_mission'"))), ('UNKNOWN', 0))


if __name__ == '__main__':
    unittest.main()
