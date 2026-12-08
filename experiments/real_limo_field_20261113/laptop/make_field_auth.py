#!/usr/bin/env python3
"""Writes the field Mission Manager's auth.json (SHA-256 hashes only). usage: make_field_auth.py KIT_SECRETS CONF_SECRETS DATA_DIR
Accepted: viewer/operator/admin (dashboard), ONE real agent 'agent-ROBOT_USER' (robot ROBOT_USER), 'rmf-adapter' (operator). No mock agent token is accepted."""
import hashlib, json, os, sys
ks, cs, data = sys.argv[1:4]; os.makedirs(data, exist_ok=True)
def h(d, n): return hashlib.sha256(open(os.path.join(d, n + '.token')).read().strip().encode()).hexdigest()
e = [{'name': 'viewer', 'role': 'viewer', 'robot_id': None, 'sha256': h(ks, 'fleet_viewer')},
     {'name': 'operator', 'role': 'operator', 'robot_id': None, 'sha256': h(ks, 'fleet_operator')},
     {'name': 'admin', 'role': 'admin', 'robot_id': None, 'sha256': h(ks, 'fleet_admin')},
     {'name': 'agent-ROBOT_USER', 'role': 'agent', 'robot_id': 'ROBOT_USER', 'sha256': h(ks, 'agent_pcu')},
     {'name': 'rmf-adapter', 'role': 'operator', 'robot_id': None, 'sha256': h(cs, 'rmf_adapter')}]
fd = os.open(os.path.join(data, 'auth.json'), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
with os.fdopen(fd, 'w') as f: json.dump({'tokens': e}, f, indent=1)
print('auth.json written (5 identities, no token values printed)')
