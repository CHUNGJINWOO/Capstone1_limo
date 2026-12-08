import sys,json,sqlite3,glob,pathlib
sys.path.insert(0,sys.argv[1]+'/tools')
import cue, check_actions as c
bag=pathlib.Path(sys.argv[2]); out=pathlib.Path(sys.argv[3]); mode=sys.argv[4]; out.mkdir(parents=True)
db=sorted(bag.glob('*.db3'))[0]
q=sqlite3.connect('file:%s?mode=ro&immutable=1'%db.resolve(),uri=True)
t0=q.execute('select min(timestamp) from messages').fetchone()[0]/1e9
now=[t0]
s=cue.Session(out/'cues',mode,'devval','H107',clock=lambda:now[0],echo=lambda *_:None)
for k,(a,b) in enumerate([(5,20),(25,40),(45,60)]):
    now[0]=t0+a; s.handle('e hold'); now[0]=t0+b; s.handle('d ok 도구 해독 확인용 구간(현장 명령 아님)')
(out/'clock.jsonl').write_text(json.dumps({'laptop_epoch':t0,'offset_s':0.0,'uncertainty_s':0.003})+'\n')
total,rows=c.run(out/'cues'/'cues.jsonl',out/'clock.jsonl',[bag],None,out/'result')
print(total['bag_integrity_ok'],total['unreadable_topics'],total['bags'][0]['messages'])
for r in rows:
    o=r['evidence']['odom']; print(r['episode'],r['quality'],r['missing'],r['video'],'moving',o and o['moving_frac'],'base',r['evidence']['base'],'safety',r['evidence']['safety'] and r['evidence']['safety']['motor_output'])
