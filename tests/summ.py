import sys,json
for l in sys.stdin:
  try: r=json.loads(l)
  except: print(l.strip()); continue
  print(f"{r['label']:24s} ok={r.get('success')} dt={r['dt']:5.1f} magnet={r.get('magnet_seq')} {'' if r.get('success') else r.get('msg','REJECTED')}")
