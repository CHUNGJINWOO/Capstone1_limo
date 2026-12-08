#!/usr/bin/env python3
"""Pre-publication check of every (path, blob) that a branch would newly publish.

Verdicts, strongest first:
  BLOCK   restricted: known restricted content (exact or similar), or an internal agent-operation record
  REDACT  publishable only after editing: harness identifiers, private terms, a user's words or work-ledger
          entries inside an otherwise normal file
  HOLD    needs a person: unknown type, binary, image or map without a recorded review, or text that assigns
          work to agents
  ALLOW   covered by the allowlist and matched by no rule above

Every commit in base..head is inspected, so material that a later commit removes is still found.
Rules and similarity are heuristics. A clean run does NOT show that nothing restricted is left; see
docs/PUBLICATION_POLICY.md. Private terms and the restricted corpus are passed in from untracked files.
"""
import argparse
import collections
import hashlib
import json
import re
import subprocess
import sys

CODE = {'py', 'sh', 'bash', 'cpp', 'hpp', 'c', 'h', 'rs', 'js', 'cjs', 'mjs', 'ts', 'css', 'html', 'cmake', 'msg', 'srv', 'action', 'bt', 'in'}
CONFIG = {'yaml', 'yml', 'xml', 'toml', 'cfg', 'conf', 'ini', 'service', 'rviz', 'sdf', 'world', 'xacro', 'urdf', 'config', 'lock', 'rc'}
DOC = {'md', 'rst'}
DATA = {'json', 'jsonl', 'csv', 'tsv', 'txt', 'log', 'sha256', 'patch', 'diff'}
MEDIA = {'pgm', 'png', 'jpg', 'jpeg', 'gif', 'webp', 'svg', 'pdf', 'zip', 'gz', 'tar', 'db', 'db3', 'mcap', 'bag', 'pcd', 'ply',
         'posegraph', 'pbstream', 'pt', 'pth', 'safetensors', 'onnx', 'so', 'pyc', 'bin', 'docx', 'hwp', 'hwpx', 'pptx', 'xlsx', 'mp4'}
NAMES_OK = {'COLCON_IGNORE', 'AMENT_IGNORE', '.gitignore', '.gitattributes', 'LICENSE', 'Makefile', 'Dockerfile', 'CMakeLists.txt'}
# An extension of this form is a kept copy of an earlier revision of a file (foo.py.before_x).
REVISION_SUFFIX = re.compile(r'^(before|orig|bak|rev)[A-Za-z0-9_]*$')

# Internal operation records, recognised by location at any depth.
RECORD_PATHS = [
    r'(^|/)harness([_-][^/]*)?/(.*/)?(session[^/]*|task[^/]*|release|verify|snapshot|postflight[^/]*|preflight[^/]*|evidence[^/]*|attach[^/]*)\.(json|jsonl|txt|log)$',
    r'(^|/)harness/(.*/)?closing\.md$',
    r'(^|/)harness_record[^/]*/',
    r'(^|/)harness_(task|posthoc_spec)\.json$',
    r'(^|/)(common_docs_before|docs_before|coordination)/',
    r'(^|/)[^/]*(COORDINATION|SLOT_QUEUE|_ASSIGNMENT|CODEX_TASK|CODEX_ACK|SUMMARY_FOR_CLAUDE|RESOURCE_RETURN|NIGHT_LOG|TMP_FOLDERS_RETENTION|APPROVAL_REQUEST|SHARED_STATE_RECORD|DOSSIER_FOR_CODEX|CODEX_DDS_EVIDENCE)[^/]*\.(md|txt|json|patch)$',
    r'(^|/)[^/]*(COMMON_DOCS?|COMMON_CONTEXT|SHARED_DOC|COLLABORATION_AND_DOC|READINESS_AND_DOC|INTEGRATION_AND_DOC)[^/]*(PROPOSAL|PATCH)[^/]*\.(md|txt|patch)$',
    r'(^|/)(OPEN_ITEMS|PARALLEL_TEST_RULES|AUDIT_REUSE_PLAN|RESOURCE_SCHEDULE|TEST_ORDER_NOTE|CODEX_REVIEW_ADDENDUM|H6_STATUS|INTEGRATION_REGISTER|POSTFLIGHT_ANALYSIS)[^/]*\.(md|txt)$',
    r'(^|/)[^/]*APPROVAL_SCOPE_DECISION[^/]*\.(md|txt)$',
    r'(^|/)[^/]*MORNING_REPORT[^/]*\.(md|txt)$',
    r'(^|/)[^/]*SECURITY_(AUDIT|ACTIONS)[^/]*\.(md|txt|json)$',
    r'(^|/)proposed/common_docs[^/]*\.(md|txt|patch)$',
    r'(^|/)installed-[^/]*(skills|list)[^/]*\.json$',
    r'(^|/)[^/]*(secret_scan|committable|audit_result)[^/]*\.(json|txt|log)$',
]
# Identifiers written by the agent harness (session and evidence ids).
HARNESS_ID = re.compile(r'\b(?:(?:claude|codex|antigravity|gemini)[A-Za-z0-9_-]*-)?20\d{6}T\d{6}-[0-9a-f]{6}\b')
# A section about exposed credentials inside an otherwise technical report.
AUDIT_SECTION = re.compile(r'(?m)^#{2,4} .*(인증 (정보|값) 노출|자격 증명 노출)')
KEY = re.compile(r'(?:^|[{,\s])["\']?([A-Za-z_]{3,24})["\']?\s*:', re.M)


def code_name(name):
    return name.rsplit('.', 1)[-1].lower() in CODE or name.endswith('CMakeLists.txt')


def prose_and_data(path, text):
    """The part of a file that record rules read: nothing for source code, and for a patch only the
    hunks whose target is not source code."""
    ext = path.rsplit('.', 1)[-1].lower()
    if ext in CODE:
        return ''
    if ext not in ('patch', 'diff'):
        return text
    parts = re.split(r'(?m)^\+\+\+ (\S+).*$', text)
    if len(parts) == 1:
        return text
    return ''.join(body for target, body in zip(parts[1::2], parts[2::2]) if not code_name(target))


def record_by_content(path, text):
    """Reason string when the content itself is an operation record, whatever the file is called."""
    text = prose_and_data(path, text)
    if text:
        keys = set(KEY.findall(text))
        actor = keys & {'agent_id', 'agent'}
        if 'session_id' in keys and actor and keys & {'worktree', 'branch', 'client', 'model', 'lease_epoch'}:
            return 'agent session record'
        if 'task_id' in keys and keys & {'scope_paths', 'lease_epoch', 'agent_id', 'released_by'}:
            return 'agent task or ownership record'
        head = text[:600]
        if re.search(r'(?m)^#.{0,60}(작업 범위 조율|담당 범위 인계|자원 순서표|에이전트 간 인계)', head):
            return 'agent coordination document'
        if re.search(r'(?m)^# .{0,40}(인증 (정보|값) 노출|자격 증명 노출)', head):
            return 'internal credential audit'
        if re.search(r'"(workspaces|selected_workspace|active_tab|panes)"\s*:', text):
            return 'terminal session snapshot'
    return None


# Statements inside technical documents, read from md/rst/txt (and their hunks in patches). They need no quotation marks.
PROSE = {'md', 'rst', 'txt', 'patch', 'diff'}
# A user's words carried into a document: "사용자: ...", "사용자 답: ...", chat references and quote placeholders.
USER_SPEECH = re.compile(
    r'(?m)^\s*(?:(?:[-*>]|#{1,4})\s*)*\*{0,2}(?:\d{1,2}:\d[\dx]\s+)?사용자(?: ?(?:답|발화|발언|설명|말씀|지시문))?\*{0,2}\s*[:：]'
    r'|사용자 (?:채팅|(?:발화|발언)(?=\s*(?:[:：),]|지시|승인)))|채팅\s*(?:지시|승인)|이 세션의 (?:질문|사용자)|\(원문 생략\)'
    # time-stamped log lines: '17:48 사용자 "..."', '23:15 사용자 보고: ...'
    r'|^\s*(?:(?:[-*>|]|#{1,4})\s*)*\*{0,2}(?:(?:20\d\d-)?\d\d-\d\d[ T])?\d{1,2}:\d[\dx](?:~[\d:x]+)?\*{0,2}\s+\*{0,2}사용자\*{0,2}'
    r'(?:\s*["“‘「\']|\s+(?:지시|요청|보고|확인|승인|진술)\*{0,2}\s*[:：(])'
    r'|^\s*(?:(?:[-*>]|#{1,4})\s*)*\*{0,2}사용자 (?:지시|요청|보고|진술)\*{0,2}\s*[:：]'
    r'|사용자 ?(?:"[^"\n]{1,60}"|“[^”\n]{1,60}”)\s*[:：(]')
# A real work-ledger entry: a named harness task, the verify/postflight outcome of a task, a lease epoch.
# Text that only explains the harness ("Postflight BLOCKED이면 ...") is not matched.
LEDGER = re.compile(
    r'(?i)\b(?:harness|task|작업)\s*`(?:d\d+[a-z]?|dist|harness|h6)-[a-z0-9][a-z0-9-]*`'
    r'|\b(?:verify|postflight)`?\s*[:=]\s*\*{0,2}(?:NOT_VERIFIED|BLOCKED\b|VERIFIED\b)'
    r'|\bverify`?\s+\*{0,2}(?:NOT_VERIFIED\b|VERIFIED\s*\d)'
    r'|\bpostflight`?\s*\*{0,2}BLOCKED\*{0,2}\s*\('
    r'|\blease epoch\s*\d|<harness-id>`?\s*\((?:codex|claude)'
    # audit prose about the live registry: how many sessions or leases there were, what state a task was in
    r'|(?:유효|활성|만료된?) ?(?:lease|임대)\s*\*{0,2}\d+\s*(?:건|개)'
    r'|\bregistry\b[^\n]{0,30}(?:세션|작업|task|lease)[^\n]{0,12}\d+\s*(?:건|개)'
    r'|(?:현재|종료|활성) 세션\s*\*{0,2}\d+\s*건|작업 상태는 \*{0,2}`?(?:proposed|claimed|active|released)(?![A-Za-z_])')
# Who was told to do what, or to wait. Needs a person to decide, so HOLD rather than REDACT.
ASSIGNMENT = re.compile(
    r'(?m)^\s*(?:[-*]|\d+\.)\s*\*{0,2}(?:Claude-0\d|Codex)\*{0,2}\s*:'
    r'|(?:Claude(?:-0\d)?|Codex)(?:은|는)? ?(?:담당|대기)(?![가-힣 ]{0,3}시간)'
    r'|(?:검토|구현|설계|분석|통합)은 \*{0,2}(?:Claude-0\d|Codex)\b'
    r'|(?:Claude-0\d|Codex)에게 (?:알린다|알리|통지|맡)')


# A finding about credentials that were written somewhere: counts of files with real values, tokens found in logs.
SECRET_FINDING = re.compile(
    r'(?:인증 (?:값|정보)|비밀 값) 파일 \*{0,2}\d+개|실제 값[^\n]{0,40}\*{0,2}\d+개'
    r'|(?:빌드 (?:산출물|로그)|colcon[^\n]{0,20}로그)[^\n]{0,60}(?:인증|메시징 토큰|환경 전체)'
    r'|(?:토큰|인증 (?:값|정보))[^\n]{0,80}(?:기록된 것을 발견|도구 출력에 표시|가렸다)')


def statement_check(path, body):
    """(verdict, reason) for internal statements in a prose file, or None."""
    if path.rsplit('.', 1)[-1].lower() not in PROSE:
        return None
    if SECRET_FINDING.search(body):
        return 'REDACT', 'credential exposure finding'
    if USER_SPEECH.search(body):
        return 'REDACT', 'user speech or chat reference'
    if LEDGER.search(body):
        return 'REDACT', 'work-ledger record in a document'
    if ASSIGNMENT.search(body):
        return 'HOLD', 'agent assignment or wait instruction without a recorded review'
    return None


AGENT_NAME = re.compile(r'(?i)claude|codex|ai-hub|antigravity|gemini')


def ownership_table(text):
    """True when a Markdown table with an owner column assigns at least two rows to agents."""
    lines = text.splitlines()
    for number, line in enumerate(lines):
        if line.startswith('|') and re.search(r'(?i)\|\s*(담당|소유|owner)[^|]*\|', line):
            rows = 0
            for row in lines[number + 2:]:
                if not row.startswith('|'):
                    break
                rows += bool(AGENT_NAME.search(row))
            if rows >= 2:
                return True
    return False


def shingles(data, size=6):
    words = re.findall(rb'\w+', data[:400_000])
    return {hashlib.blake2b(b' '.join(words[i:i + size]), digest_size=8).digest() for i in range(len(words) - size + 1)}


class Checker:
    def __init__(self, restricted=(), terms=(), reviewed=(), threshold=0.6, minimum=30):
        """restricted: [(label, bytes)], terms: private strings, reviewed: blob shas a person has approved."""
        self.exact = {hashlib.sha1(b'blob %d\0' % len(d) + d).hexdigest(): n for n, d in restricted}
        self.sizes, self.index = [], collections.defaultdict(list)
        for number, (name, data) in enumerate(restricted):
            found = shingles(data)
            self.sizes.append((name, len(found)))
            if len(found) >= minimum:
                for item in found:
                    self.index[item].append(number)
        self.terms = [t.encode() for t in terms if t]
        self.reviewed = set(reviewed)
        self.threshold, self.minimum = threshold, minimum

    def similar(self, data):
        mine = shingles(data)
        if len(mine) < self.minimum:
            return None
        counts = collections.Counter(n for item in mine for n in self.index.get(item, ()))
        for number, shared in counts.most_common(3):
            name, size = self.sizes[number]
            if shared / size >= self.threshold or shared / len(mine) >= self.threshold:
                return f'similar to restricted material ({shared}/{len(mine)} new, {shared}/{size} known): {name}'
        return None

    def check(self, path, sha, data):
        base = path.rsplit('/', 1)[-1]
        ext = base.rsplit('.', 1)[-1].lower() if '.' in base else ''
        if sha in self.exact:
            return 'BLOCK', f'identical to restricted material: {self.exact[sha]}'
        for rule in RECORD_PATHS:
            if re.search(rule, path):
                return 'BLOCK', 'operation record by location'
        binary = b'\0' in data[:8000]
        text = '' if binary else data.decode('utf-8', 'replace')
        reason = None if binary else record_by_content(path, text)
        reviewed = sha in self.reviewed
        if reason and not reviewed:
            return 'BLOCK', reason
        similar = self.similar(data) if not binary else None
        if similar and not reviewed:
            return 'BLOCK', similar
        if any(t in data for t in self.terms):
            return 'REDACT', 'private term'
        body = '' if binary or reviewed else prose_and_data(path, text)
        if HARNESS_ID.search(body):
            return 'REDACT', 'harness identifier'
        if AUDIT_SECTION.search(body):
            return 'REDACT', 'credential audit section'
        found = statement_check(path, body)
        if found:
            return found
        if ownership_table(body):
            return 'HOLD', 'table assigning work to agents without a recorded review'
        known = ext in CODE | CONFIG | DOC | DATA or base in NAMES_OK or REVISION_SUFFIX.match(ext)
        if (binary or ext in MEDIA or not known) and not reviewed:
            return 'HOLD', 'image, map, binary or unknown type without a recorded review'
        return 'ALLOW', ''


def git(repo, *args):
    return subprocess.run(['git', '-C', repo, *args], capture_output=True, check=True).stdout


def new_pairs(repo, base, head):
    """Every (path, blob) added or changed by any commit in base..head, merges compared with their first parent."""
    pairs = {}
    for commit in git(repo, 'rev-list', '--reverse', f'{base}..{head}').decode().split():
        raw = git(repo, 'diff-tree', '-r', '-z', '--no-renames', '--no-commit-id', '--diff-filter=AMT', '--root',
                  f'{commit}^1', commit).split(b'\0')
        for meta, path in zip(raw[0::2], raw[1::2]):
            sha = meta.split()[3].decode()
            pairs.setdefault((path.decode('utf-8', 'surrogateescape'), sha), commit)
    return pairs


def run(repo, base, head, checker):
    pairs = new_pairs(repo, base, head)
    reader = subprocess.Popen(['git', '-C', repo, 'cat-file', '--batch'], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    results = []
    for (path, sha), commit in sorted(pairs.items()):
        reader.stdin.write(sha.encode() + b'\n')
        reader.stdin.flush()
        header = reader.stdout.readline().split()
        if len(header) < 3:          # submodule link
            results.append(('HOLD', 'not a blob', path, sha, commit))
            continue
        data = reader.stdout.read(int(header[2]))
        reader.stdout.read(1)
        verdict, reason = checker.check(path, sha, data)
        results.append((verdict, reason, path, sha, commit))
    reader.stdin.close()
    reader.stdout.close()
    reader.wait()
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--repo', default='.')
    parser.add_argument('--base', default='origin/main')
    parser.add_argument('--head', default='HEAD')
    parser.add_argument('--restricted-tsv', help='untracked list: category<TAB>blob<TAB>path of known restricted files')
    parser.add_argument('--terms', help='untracked file, one private string per line (host and account names)')
    parser.add_argument('--reviewed', help='untracked list: blob<TAB>path<TAB>reason of files a person approved')
    parser.add_argument('--report', help='write every verdict as TSV')
    args = parser.parse_args(argv)

    def rows(path):
        return [line.rstrip('\n').split('\t') for line in open(path, encoding='utf-8') if line.strip() and not line.startswith('#')] if path else []

    restricted = [(r[2], git(args.repo, 'cat-file', 'blob', r[1])) for r in rows(args.restricted_tsv) if r[1] != 'blob']
    checker = Checker(restricted, [r[0] for r in rows(args.terms)], [r[0] for r in rows(args.reviewed)])
    results = run(args.repo, args.base, args.head, checker)
    if args.report:
        with open(args.report, 'w', encoding='utf-8', errors='surrogateescape') as out:
            out.write('verdict\treason\tpath\tblob\tfirst_commit\n')
            out.writelines('\t'.join(r) + '\n' for r in results)
    count = collections.Counter(r[0] for r in results)
    print(json.dumps({'checked': len(results), **{k: count.get(k, 0) for k in ('BLOCK', 'REDACT', 'HOLD', 'ALLOW')}}))
    return 0 if not (count['BLOCK'] or count['REDACT'] or count['HOLD']) else 1


if __name__ == '__main__':
    sys.exit(main())
