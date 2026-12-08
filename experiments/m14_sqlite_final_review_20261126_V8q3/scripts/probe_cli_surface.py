"""독립 탐침 A: 구버전(현재 운영 JSON) CLI와 후보 CLI의 명령·옵션 표면 비교. 후보의 자체 시험과 무관하게 --help 출력만으로 비교한다.
검증 수준: static(도움말 파싱). 실제 동작 호환은 probe_cutover.py에서 별도 확인."""
import re, subprocess, sys, json
D = "/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126"
OLD = [sys.executable, "-B", f"{D}/scripts/agent_harness/harness.py"]
NEW = [sys.executable, "-B", f"{D}/experiments/agent_harness_m14_cutover_20261126/harness_sqlite.py"]

def helptext(cmd):
    r = subprocess.run(cmd + ["--help"], capture_output=True, text=True, timeout=30); return r.stdout + r.stderr

def tree(cmd, path=()):
    txt = helptext(cmd)
    flags = set(re.findall(r"(?<![\w-])(--[a-z][a-z0-9-]*)", txt)) - {"--help"}
    out = {" ".join(path) or "<root>": sorted(flags)}
    m = re.search(r"\{([a-z0-9_,-]+)\}", txt.split("positional arguments")[0] if "positional arguments" in txt else txt)
    if m and len(path) < 3:
        for sub in m.group(1).split(","):
            out.update(tree(cmd[:len(cmd)] + [sub] if False else cmd + [sub], path + (sub,)))
    return out

old, new = tree(OLD), tree(NEW)
missing_cmd = sorted(set(old) - set(new)); extra_cmd = sorted(set(new) - set(old))
missing_flags = {k: sorted(set(old[k]) - set(new.get(k, []))) for k in old if k in new and set(old[k]) - set(new[k])}
print(json.dumps({"old_commands": len(old), "new_commands": len(new), "missing_in_candidate": missing_cmd,
                  "extra_in_candidate": extra_cmd, "missing_flags": missing_flags}, ensure_ascii=False, indent=1))
