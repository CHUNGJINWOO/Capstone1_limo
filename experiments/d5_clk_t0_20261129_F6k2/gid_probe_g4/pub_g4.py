"""G-4 발행자: 참가자(rclpy context)·노드·토픽 구성을 만들고 본문 '<프로세스>-<context>-<노드>-<h|r>:<순번>'을 0.2 s마다 보낸다.

ROS 2 Humble에서는 context 하나가 DDS 참가자 하나라는 것이 전제이며, **그 전제 자체를 이 시험이 GID로 확인**한다.
사용: pub_g4.py multi <프로세스> <1단계 s> <2단계 s>
        context c1(노드 n1: 상태 h·프로브 r, 노드 n2: h)과 c2(n1: h·r)를 만든다. 1단계 뒤 c1만 끝내고 c3(n1: h·r)을 새로 만든다.
      pub_g4.py pair <프로세스> <초>          context c1(n1: h·r)
노드 이름 n1은 모든 참가자에서 같은 'g4_pub'을 쓴다(노드 이름이 신원이 될 수 없음을 보이기 위함).
본문 꼬리표는 시험 발행자의 **자기 신고**다(협조하는 시험 프로세스라는 가정).
"""
import sys
import time

import rclpy
from rclpy.context import Context
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

TOPIC = {'h': '/gid_probe/health', 'r': '/gid_probe/probe_resp'}
QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
N1 = ('n1', 'g4_pub', ('h', 'r'))
N2 = ('n2', 'g4_pub_b', ('h',))


def log(*parts):
    print(*parts, '%.3f' % time.time(), flush=True)


class Participant:
    """context 하나(=참가자 하나)와 그 안의 노드·발행자."""

    def __init__(self, proc, ctx_label, nodes):
        self.label = '%s-%s' % (proc, ctx_label)
        self.context = Context()
        rclpy.init(context=self.context)
        self.nodes, self.publishers = [], []
        for node_label, name, roles in nodes:
            node = rclpy.create_node(name, context=self.context, start_parameter_services=False, enable_rosout=False)
            self.nodes.append(node)
            for role in roles:
                tag = '%s-%s-%s' % (self.label, node_label, role)
                self.publishers.append((tag, node.create_publisher(String, TOPIC[role], QOS)))
        log('event created', self.label)

    def close(self):
        for node in self.nodes:
            node.destroy_node()
        rclpy.shutdown(context=self.context)
        log('event destroyed', self.label)


def publish(participants, seconds, seq):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for part in participants:
            for tag, pub in part.publishers:
                seq[tag] = seq.get(tag, 0) + 1
                pub.publish(String(data='%s:%d' % (tag, seq[tag])))
                log('sent %s:%d matched=%d' % (tag, seq[tag], pub.get_subscription_count()))
        time.sleep(0.2)


def main():
    mode, proc = sys.argv[1], sys.argv[2]
    seq = {}
    if mode == 'multi':
        first, second = float(sys.argv[3]), float(sys.argv[4])
        c1 = Participant(proc, 'c1', (N1, N2))
        c2 = Participant(proc, 'c2', (N1,))
        publish((c1, c2), first, seq)
        c1.close()                                        # 같은 프로세스 안의 참가자 재시작: c1을 없애고 c3을 만든다
        c3 = Participant(proc, 'c3', (N1,))
        publish((c2, c3), second, seq)
        c2.close()
        c3.close()
    elif mode == 'pair':
        c1 = Participant(proc, 'c1', (N1,))
        publish((c1,), float(sys.argv[3]), seq)
        c1.close()
    else:
        sys.exit('unknown mode')


if __name__ == '__main__':
    main()
