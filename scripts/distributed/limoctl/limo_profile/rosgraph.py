"""실행 중 ROS 2 그래프 조회(읽기 전용) — `ros2` CLI를 실행의 네트워크 네임스페이스·도메인 안에서 부른다.

왜 rclpy 대신 CLI인가: 검사 대상 실행은 별도 netns 안에 있다. 이 프로세스가 그 netns에 들어가 노드를 만들면 실행 그래프에 검사 노드가
섞인다(그것도 검사 대상이 된다). CLI는 짧게 떴다 사라지는 노드로 조회만 하고, 실행 환경(nsenter + 같은 ROS 환경 변수)을 그대로 쓴다.
`--no-daemon`: ros2 daemon(백그라운드 캐시 프로세스)을 띄우지 않는다 — 띄우면 실행 종료 뒤 남는 프로세스가 된다(첫 mock·replay 실행의 누수 검사에서 발견).
한계: discovery 지연이 있어 방금 뜬 노드를 놓칠 수 있다 → 호출자는 "보지 못함"을 "없음"으로 확정하지 않고 여러 번 확인한다.
"""
import re

# daemon 없이 조회할 때 discovery를 기다리는 시간[s]. 너무 짧으면 방금 뜬 노드를 놓친다(Gazebo 첫 실행의 P11R 오판에서 확인).
SPIN = "2.0"


def parse_topic_info(text):
    """`ros2 topic info -v` 출력 → {'publishers': [node...], 'subscribers': [node...]}"""
    out = {"publishers": [], "subscribers": []}
    node, kind = None, None
    for line in text.splitlines():
        line = line.strip()
        m = re.match(r"Node name:\s*(\S+)", line)
        if m:
            node = m.group(1)
            continue
        m = re.match(r"Endpoint type:\s*(\S+)", line)
        if m and node:
            kind = m.group(1)
            (out["publishers"] if kind == "PUBLISHER" else out["subscribers"]).append(node)
            node = None
    return out


def topic_info(execf, topic, timeout=10):
    rc, text = execf(["ros2", "topic", "info", "-v", "--no-daemon", "--spin-time", SPIN, topic], timeout)
    if rc != 0:
        return None  # 토픽 없음 또는 조회 실패 — 호출자가 구분
    return parse_topic_info(text)


def node_list(execf, timeout=10):
    rc, text = execf(["ros2", "node", "list", "--no-daemon", "--spin-time", SPIN], timeout)
    return None if rc != 0 else sorted({ln.strip().split("/")[-1] for ln in text.splitlines() if ln.strip()})


def topic_list(execf, timeout=10):
    rc, text = execf(["ros2", "topic", "list", "--no-daemon", "--spin-time", SPIN], timeout)
    return None if rc != 0 else sorted({ln.strip() for ln in text.splitlines() if ln.strip()})


def param_dump(execf, node, timeout=15):
    rc, text = execf(["ros2", "param", "dump", "--no-daemon", "--spin-time", SPIN, node], timeout)
    return None if rc != 0 else text
