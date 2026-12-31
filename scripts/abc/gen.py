"""Write LibreLane's ABC scripts (construct_abc_script.py, main 2026-12-31) for
every SYNTH_STRATEGY, with default flags, CLOCK_PERIOD and MAX_FANOUT from
src/config.json. Usage: python scripts/abc/gen.py"""
import json, os
here = os.path.dirname(os.path.abspath(__file__))
cfg = json.load(open(os.path.join(here, "..", "..", "src", "config.json")))
D = float(cfg["CLOCK_PERIOD"]) * 1000
fo = int(cfg.get("MAX_FANOUT_CONSTRAINT", 10))
b, rw, rf, rwz, rfz, rsK = "balance", "drw -l", "drf -l", "drw -l -z", "drf -l -z", "resub -K "
resyn2 = f"{b}; {rw}; {rf}; {b}; {rw}; {rwz}; {b}; {rfz}; {rwz}; {b}"
choice = f"fraig_store; {resyn2}; fraig_store; {resyn2}; fraig_store; fraig_restore"
choice2 = f"fraig_store; {b}; fraig_store; {resyn2}; fraig_store; {resyn2}; fraig_store; {resyn2}; fraig_store; fraig_restore"
map_old_dly = "map -p -B 0.2 -A 0.9 -M 0"
retime_area, retime_dly = f"retime -D {D:g} -M 5", f"retime -D {D:g} -M 6"
map_new_area = "amap -m -Q 0.1 -F 20 -A 20 -C 5000"

def script(st):
    L = []
    p = L.append
    if st == "AREA 3":
        for x in ["strash", "dch", "map -B 0.9", "topo", "stime -c", f"buffer -c -N {fo}", "upsize -c", "dnsize -c"]:
            p(x)
    elif st == "DELAY 4":
        for x in ["&get -n", "&st", "&dch", "&nf"]:
            p(x)
        for _ in range(5):
            for x in ["&st", "&syn2", "&if -g -K 6", "&synch2", "&nf"]:
                p(x)
        for x in ["&put", f"buffer -c -N {fo}", "topo", "stime -c", "upsize -c", "dnsize -c"]:
            p(x)
    else:
        p("fx"); p("strash"); p(rf)
        p(choice2 if st == "AREA 2" else resyn2)
        p(retime_area if (st.startswith("AREA ") or st == "DELAY 3") else retime_dly)
        p("scleanup")
        if st in ("AREA 4", "DELAY 2"):
            p(choice)
        elif st != "DELAY 0":
            p(choice2)
        p(map_new_area if (st.startswith("AREA ") or st == "DELAY 3") else map_old_dly)
        if st in ("AREA 1", "AREA 2"):
            p(choice2); p(map_new_area)
        elif st == "DELAY 1":
            p(choice2); p("map")
        elif st == "DELAY 2":
            p(choice); p("map")
        elif st == "DELAY 3":
            p(choice2); p(map_old_dly)
        p(f"retime -D {D:g}")
        for x in ["&get -n", "&st", "&dch", "&nf", "&put"]:
            p(x)
    p("stime -p"); p("print_stats -m")
    return "\n".join(L) + "\n"

for st in ["AREA 0", "AREA 1", "AREA 2", "AREA 3", "AREA 4", "DELAY 0", "DELAY 1", "DELAY 2", "DELAY 3", "DELAY 4"]:
    with open(os.path.join(here, st.replace(" ", "_") + ".abc"), "w") as f:
        f.write(script(st))
print("written")
