import podlab as P, time, statistics as st, random, json, sys

def pulses(frame, reps=2, power=0.3, dwell=300):
    P.set_params(frameUs=frame)
    time.sleep(0.3)
    P.cmd("rec"); time.sleep(0.1)
    seq=[]
    for _ in range(reps): seq+=[power,0,-power,0]
    P.cmd("pseq", v=",".join(map(str,seq)), dwell=dwell)
    P.wait_seq(len(seq)*dwell/1000+4)
    d=P.rows()
    out=[]
    segs=[];cur=None
    for r in d:
        if r["mode"]!=1: continue
        if cur is None or r["out"]!=cur[0]: cur=[r["out"],[]]; segs.append(cur)
        cur[1].append(r)
    for o,rs in segs:
        if o==0: continue
        u0=rs[0]["unw"]; res={"p":o}
        for th in (1.5,5,15):
            res["t%g"%th]=next((r["t_ms"]-rs[0]["t_ms"] for r in rs if abs(r["unw"]-u0)>th),None)
        out.append(res)
    return out, P.loop_stats(d)

if __name__=="__main__":
    arms=[float(a) for a in sys.argv[1].split(",")]
    blocks=int(sys.argv[2]); power=float(sys.argv[3]) if len(sys.argv)>3 else 0.3
    rnd=random.Random(int(time.time()))
    allres={a:[] for a in arms}
    for b in range(blocks):
        order=arms[:]; rnd.shuffle(order)
        for a in order:
            res,ls=pulses(a,power=power)
            for r in res: r["block"]=b
            allres[a]+=res
    P.set_params(frameUs=20000)
    s=P.state()
    json.dump({"arms":{str(k):v for k,v in allres.items()},"volts":s["volts"],"power":power},open("runs/%s-latency.json"%time.strftime("%Y%m%d-%H%M%S"),"w"))
    print("volts",s["volts"])
    for a in arms:
        for sgn in (1,-1):
            rr=[r for r in allres[a] if r["p"]*sgn>0]
            line="frame %6.0f p%+d n=%2d"%(a,sgn,len(rr))
            for th in ("t1.5","t5","t15"):
                v=[r[th] for r in rr if r[th] is not None]
                line+="  %s %.1f±%.1f"%(th,st.mean(v),st.stdev(v) if len(v)>1 else 0)
            print(line)
