import re, sys, datetime
f,a,b=sys.argv[1],float(sys.argv[2]),float(sys.argv[3])
for n,l in enumerate(open(f,errors='replace'),1):
    m=re.search(r'\[(179\d{7}\.\d+)\]',l)
    if m and a<=float(m.group(1))<=b:
        t=datetime.datetime.fromtimestamp(float(m.group(1))).strftime('%H:%M:%S.%f')[:-3]
        s=re.sub(r'\x1b\[[0-9;]*m|\[34m|\[1m|\[0m','',l.strip()); s=re.sub(r'\[179\d{7}\.\d+\] ','',s)
        print(n,t,s[:260])
