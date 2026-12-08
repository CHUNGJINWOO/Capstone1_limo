"""SIM_ONLY RMF lift interface, without navigation or real lift access."""
from abc import ABC, abstractmethod

class LiftBackend(ABC):
    @abstractmethod
    def request(self, lift_id, session_id, floor):
        """Request only; never implies arrival or a safe boarding condition."""

class RealLiftBackend(LiftBackend):
    def request(self, lift_id, session_id, floor):
        raise NotImplementedError('Real elevator integration is disabled')

class SimRmfLiftBackend(LiftBackend):
    def __init__(self, node, *, sim_only=False):
        if sim_only is not True:
            raise ValueError('Explicit SIM_ONLY selection required')
        from rmf_lift_msgs.msg import LiftRequest
        self._msg_type = LiftRequest
        self._node = node
        self._publisher = node.create_publisher(LiftRequest, '/lift_requests', 10)
    def request(self, lift_id, session_id, floor):
        if not all(isinstance(v, str) and v.strip() for v in (lift_id,session_id,floor)):
            raise ValueError('lift, session and floor must be nonempty')
        m=self._msg_type(); m.lift_name=lift_id; m.session_id=session_id
        m.destination_floor=floor; m.request_type=m.REQUEST_AGV_MODE
        m.door_state=m.DOOR_OPEN; m.request_time=self._node.get_clock().now().to_msg()
        self._publisher.publish(m)

def arrival_confirmed(state, *, lift_id, session_id, floor, fresh):
    # Callers must establish freshness from a trusted same-session observation.
    return bool(fresh is True and state.lift_name == lift_id and state.session_id == session_id
                and state.current_floor == floor and state.motion_state == state.MOTION_STOPPED
                and state.door_state == state.DOOR_OPEN)
