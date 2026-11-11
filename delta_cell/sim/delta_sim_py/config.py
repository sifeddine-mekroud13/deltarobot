"""Run options (RUNNING_guide.md): config/options.yaml lists every option; layers, later wins:
  1. defaults (robot.yaml where an option has one: it must match the CAD, so the robot itself is not an option);
  2. config/scenarios/<scenario>.yaml;
  3. key=value on the command line (a bare word = on; lists with commas; ranges lo:hi).
`from=<run>/config_resolved.yaml` starts from a past run's exact settings instead (then key=value on top).
Unknown keys and bad values are errors.
"""
import datetime
import os

import yaml

from .robot import ROOT, load

OPTIONS = os.path.join(ROOT, "config", "options.yaml")
SCENARIOS = os.path.join(ROOT, "config", "scenarios")
COLOURS = os.path.join(ROOT, "config", "colours.yaml")


class OptionError(ValueError):
    pass


def specs():
    """{name: spec} and the section of each, in file order."""
    raw = yaml.safe_load(open(OPTIONS))
    out, sections = {}, {}
    for sec, opts in raw.items():
        for name, sp in opts.items():
            out[name] = sp
            sections[name] = sec
    return out, sections


def _robot_default(sp, robot_cfg):
    v = robot_cfg
    for key in sp["robot"].split("."):
        v = v[key]
    s = sp.get("scale", 1)
    return [x * s for x in v] if isinstance(v, list) else v * s


def parse_value(name, sp, raw):
    t = sp["type"]
    s = raw if not isinstance(raw, str) else raw.strip()
    try:
        if t == "bool":
            if isinstance(s, bool):
                v = s
            elif str(s).lower() in ("on", "true", "1", "yes"):
                v = True
            elif str(s).lower() in ("off", "false", "0", "no"):
                v = False
            else:
                raise ValueError
        elif t == "int":
            v = int(s)
        elif t == "float":
            v = float(s)
        elif t == "speed":
            v = "max" if str(s).lower() == "max" else float(s)
        elif t == "int_or_none":
            v = None if s in (None, "none", "") else int(s)
        elif t == "str":
            v = str(s)
        elif t == "choice":
            v = str(s)
        elif t == "int_list":
            v = [int(x) for x in (s if isinstance(s, list) else str(s).split(","))]
        elif t == "str_list":
            v = [str(x).strip() for x in (s if isinstance(s, list) else str(s).split(","))]
        elif t == "range":
            lo, hi = (s if isinstance(s, list) else str(s).split(":"))
            v = [float(lo), float(hi)]
            if v[0] > v[1]:
                raise ValueError
        else:
            raise OptionError(f"options.yaml: unknown type {t!r} for {name}")
    except (ValueError, TypeError):
        raise OptionError(f"bad value for {name}: {raw!r} (expected {t}"
                          + (f", one of {sp['choices']}" if "choices" in sp else "") + ")") from None
    if "choices" in sp and v not in sp["choices"]:
        raise OptionError(f"bad value for {name}: {v!r} (one of {sp['choices']})")
    nums = v if isinstance(v, list) and t == "range" else [v] if isinstance(v, (int, float)) and not isinstance(v, bool) else []
    for x in nums:
        if "min" in sp and x < sp["min"]:
            raise OptionError(f"{name} = {x} is below its minimum {sp['min']}")
        if "max" in sp and x > sp["max"]:
            raise OptionError(f"{name} = {x} is above its maximum {sp['max']}")
    return v


def defaults(robot_cfg=None):
    robot_cfg = robot_cfg or load()
    sp, _ = specs()
    out = {}
    for name, s in sp.items():
        d = _robot_default(s, robot_cfg) if "robot" in s else s["default"]
        out[name] = parse_value(name, s, d)
    return out


def parse_args(argv):
    """key=value tokens -> dict of raw strings (bare words = 'on')."""
    kv = {}
    for tok in argv:
        if tok.startswith("--"):
            raise OptionError(f"unknown option {tok!r} (options are key=value; see --help)")
        k, sep, v = tok.partition("=")
        kv[k.strip()] = v if sep else "on"
    return kv


def resolve(argv, robot_cfg=None):
    """Resolved options dict (+ '_meta') from command-line tokens."""
    sp, _ = specs()
    kv = parse_args(argv)
    unknown = [k for k in kv if k not in sp and k != "from"]
    if unknown:
        raise OptionError(f"unknown option{'s' if len(unknown) > 1 else ''}: {', '.join(unknown)} (see --help)")
    meta = dict(argv=list(argv), layers=[])
    if "from" in kv:
        src = kv.pop("from")
        base = yaml.safe_load(open(src))
        base.pop("_meta", None)
        bad = [k for k in base if k not in sp]
        if bad:
            raise OptionError(f"{src}: unknown option(s) {bad}")
        opts = {k: parse_value(k, sp[k], v) for k, v in base.items()}
        for k in sp:
            opts.setdefault(k, defaults(robot_cfg)[k])
        meta["layers"].append(f"from {src}")
    else:
        opts = defaults(robot_cfg)
        meta["layers"].append("defaults (robot.yaml where set)")
        scen = parse_value("scenario", sp["scenario"], kv.get("scenario", opts["scenario"]))
        path = os.path.join(SCENARIOS, f"{scen}.yaml")
        if not os.path.exists(path):
            have = sorted(f[:-5] for f in os.listdir(SCENARIOS) if f.endswith(".yaml"))
            raise OptionError(f"unknown scenario {scen!r} (have: {', '.join(have)})")
        sc = yaml.safe_load(open(path)) or {}
        bad = [k for k in sc if k not in sp]
        if bad:
            raise OptionError(f"scenario {scen}: unknown option(s) {bad}")
        for k, v in sc.items():
            opts[k] = parse_value(k, sp[k], v)
        opts["scenario"] = scen
        meta["layers"].append(f"scenario {scen}")
    for k, v in kv.items():
        opts[k] = parse_value(k, sp[k], v)
    if kv:
        meta["layers"].append("command line: " + " ".join(f"{k}={v}" for k, v in kv.items()))
    check(opts)
    opts["_meta"] = meta
    return opts


def check(o):
    """Checks across options."""
    colours = yaml.safe_load(open(COLOURS))
    for c in o["colours"]:
        if c not in colours["colours"]:
            raise OptionError(f"colours: unknown colour {c!r} (config/colours.yaml has {list(colours['colours'])})")
    if len(o["colours"]) != 3:
        raise OptionError("colours: exactly 3 classes (bins 0, 1, 2)")
    lanes = load()["cell"]["lanes_y"]
    for k in o["lanes"]:
        if not 0 <= k < len(lanes):
            raise OptionError(f"lanes: lane {k} does not exist (0 to {len(lanes) - 1})")
    if o["max_abreast"] > len(o["lanes"]):
        o["max_abreast"] = len(o["lanes"])


def run_dir(opts):
    stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    base = opts["log_dir"]
    if not os.path.isabs(base):
        base = os.path.join(ROOT, base)
    d = os.path.join(base, f"{stamp}_{opts['scenario']}_seed{opts['seed']}")
    os.makedirs(d, exist_ok=True)
    return d


def dump(opts, path):
    """config_resolved.yaml: every option with the value used (reload with from=)."""
    out = {k: v for k, v in opts.items() if k != "_meta"}
    with open(path, "w") as f:
        f.write("# Every option of this run. Rerun it exactly: ./run_demo.sh from=" + path + "\n")
        f.write("# Layers: " + "; ".join(opts.get("_meta", {}).get("layers", [])) + "\n")
        yaml.safe_dump(out, f, sort_keys=False)


def fmt_value(v):
    if isinstance(v, bool):
        return "on" if v else "off"
    if isinstance(v, list):
        return (":" if len(v) == 2 and all(isinstance(x, float) for x in v) else ",").join(
            f"{x:g}" if isinstance(x, float) else str(x) for x in v)
    if v is None:
        return "none"
    return f"{v:g}" if isinstance(v, float) else str(v)


def help_text():
    sp, sections = specs()
    d = defaults()
    lines = ["usage: ./run_demo.sh [option=value ...]    (spec: RUNNING_guide.md)", "",
             "  Layers, later wins: defaults (robot.yaml where set) < scenario=<name> < option=value.",
             "  on/off for switches (a bare word = on), lists with commas (lanes=0,2), ranges lo:hi (cap_mass=2:6).",
             "  from=runs/<folder>/config_resolved.yaml reruns a past run exactly.", ""]
    last = None
    for name, s in sp.items():
        if sections[name] != last:
            last = sections[name]
            lines.append(f"{last}:")
        unit = f" {s['unit']}" if s.get("unit") else ""
        src = " (robot.yaml)" if "robot" in s else ""
        ch = f"  [{' | '.join(map(str, s['choices']))}]" if "choices" in s else ""
        lines.append(f"  {name:22s} {fmt_value(d[name]) + unit + src:28s} {s['help']}{ch}")
    scen = sorted(f[:-5] for f in os.listdir(SCENARIOS) if f.endswith(".yaml"))
    lines += ["", "Scenarios: " + ", ".join(scen)]
    return "\n".join(lines)
