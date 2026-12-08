"""두 argparse 계약을 명령별로 비교한다. 상태 저장소는 열지 않는다."""
import argparse
import json

import harness_sqlite
import harness as legacy
import preflight


def walk(parser, prefix=()):
    schema, children = {}, []
    for action in parser._actions:
        if isinstance(action, argparse._SubParsersAction):
            children += list(action.choices.items())
        else:
            key = "/".join(action.option_strings) or action.dest
            default = action.default
            schema[key] = dict(dest=action.dest, default=default, required=action.required,
                               nargs=action.nargs, choices=list(action.choices) if action.choices else None,
                               type=action.type.__name__ if action.type else None,
                               action=type(action).__name__)
    yield " ".join(prefix) or "(global)", schema
    for name, child in children:
        yield from walk(child, prefix + (name,))


if __name__ == "__main__":
    old = dict(walk(legacy.build_parser()))
    new = dict(walk(harness_sqlite.parser()))
    m0 = dict(walk(preflight.build_arg_parser()))["(global)"]
    old["preflight"] = new["preflight"] = m0
    report = {}
    for name in sorted(old.keys() | new.keys()):
        a, b = old.get(name, {}), new.get(name, {})
        report[name] = dict(json=a if name in old else None, sqlite=b if name in new else None,
                            changed=[key for key in sorted(a.keys() | b.keys()) if a.get(key) != b.get(key)])
    print(json.dumps(report, ensure_ascii=False, indent=2))
