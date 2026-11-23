import json, sys
exec(open("fk_rows.py").read().split("res = {")[0])
inp = json.load(open(sys.argv[1]))
out = {k: state(v) for k, v in inp["states"].items()}
json.dump(out, open(sys.argv[2], "w"), default=float)
