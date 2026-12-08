"""분산 Gazebo 실행기의 기존 인자로 2×2 위치추정 변수만 지정한다."""
import argparse
from pathlib import Path


MOTIONS = {
    'diff': 'robot_model_type=nav2_amcl::DifferentialMotionModel',
    'omni': ('robot_model_type=nav2_amcl::OmniMotionModel,'
             'alpha1=0.15,alpha2=0.10,alpha3=0.10,alpha4=0.08,alpha5=0.02'),
}
PROFILES = {'A': ('f4', 'diff'), 'B': ('plicp', 'diff'),
            'C': ('f4', 'omni'), 'D': ('plicp', 'omni')}


def environment(profile: str, nav_profile: str) -> dict[str, str]:
    # O6는 AMCL 선택과 별개인 제어기 변수다. 네 조합에 같은 값을 적용한다.
    estimator, amcl = PROFILES[profile]
    return {
        'D5_ESTIMATOR': estimator,
        'D5_AMCL_PARAMS': MOTIONS[amcl],
        'D5_NAV_PROFILE': nav_profile,
        'D5_PLICP_NODE': str(Path(__file__).with_name('plicp_odom_node.py').resolve()),
    }


if __name__ == '__main__':
    import shlex
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', choices=PROFILES)
    parser.add_argument('--nav-profile', choices=('base', 'o6'), default='base')
    args = parser.parse_args()
    for key, value in environment(args.profile, args.nav_profile).items():
        print(f'export {key}={shlex.quote(value)}')
